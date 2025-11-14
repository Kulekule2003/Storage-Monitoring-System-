// Storage monitor — AVR-style (no Arduino libs)
// For Arduino Uno (ATmega328P). Uses direct register access.

#define F_CPU 16000000UL
#include <avr/io.h>
#include <util/delay.h>
#include <avr/interrupt.h>
#include <stdint.h>
#include <string.h>

/* ========================= USER EDITABLE ========================= */
#define TEMP_THRESHOLD_C    50
#define HUM_THRESHOLD_PCT   70
#define DIST_THRESHOLD_CM   10

const char SMS_TEMP[] = "TEMP TOO HIGH!";
const char SMS_HUM[]  = "HUMIDITY ALERT!";
const char SMS_FULL[] = "STORAGE FULL!";
/* ================================================================= */

/* Pin definitions (port/bit) */
#define LCD_RS_PORT PORTD
#define LCD_RS_DDR  DDRD
#define LCD_RS_PIN  PD6

#define LCD_E_PORT PORTD
#define LCD_E_DDR  DDRD
#define LCD_E_PIN  PD7

/* LCD data lines D4..D7 are on PORTC bits PC0..PC3 */
#define LCD_DATA_PORT PORTC
#define LCD_DATA_DDR  DDRC
#define LCD_D4_BIT PC0
#define LCD_D5_BIT PC1
#define LCD_D6_BIT PC2
#define LCD_D7_BIT PC3

/* Contrast PWM pin (connect to V0) -> PD5 (OC0B) */
#define CONTRAST_DDR DDRD
#define CONTRAST_PORT PORTD
#define CONTRAST_PIN PD5

/* HC-SR04 */
#define SR_TRIG_PORT PORTB
#define SR_TRIG_DDR  DDRB
#define SR_TRIG_PIN  PB0   // D8
#define SR_ECHO_PINB PIND
#define SR_ECHO_PIN  PD2   // D2 (input)

/* DHT11 on PD3 */
#define DHT_DDR DDRD
#define DHT_PORT PORTD
#define DHT_PIN_RD PIND
#define DHT_PIN PD3  // D3

/* Buzzer */
#define BUZZER_PORT PORTB
#define BUZZER_DDR  DDRB
#define BUZZER_BIT  PB1  // D9

/* LCD helpers */
static inline void lcd_enable_pulse(void) {
    LCD_E_PORT |= (1<<LCD_E_PIN);
    _delay_us(1);
    LCD_E_PORT &= ~(1<<LCD_E_PIN);
    _delay_us(40);
}

static void lcd_write_nibble(uint8_t nib) {
    if (nib & 0x01) LCD_DATA_PORT |= (1<<LCD_D4_BIT); else LCD_DATA_PORT &= ~(1<<LCD_D4_BIT);
    if (nib & 0x02) LCD_DATA_PORT |= (1<<LCD_D5_BIT); else LCD_DATA_PORT &= ~(1<<LCD_D5_BIT);
    if (nib & 0x04) LCD_DATA_PORT |= (1<<LCD_D6_BIT); else LCD_DATA_PORT &= ~(1<<LCD_D6_BIT);
    if (nib & 0x08) LCD_DATA_PORT |= (1<<LCD_D7_BIT); else LCD_DATA_PORT &= ~(1<<LCD_D7_BIT);
    lcd_enable_pulse();
}

static void lcd_write_byte(uint8_t rs, uint8_t data) {
    if (rs) LCD_RS_PORT |= (1<<LCD_RS_PIN); else LCD_RS_PORT &= ~(1<<LCD_RS_PIN);
    lcd_write_nibble((data>>4) & 0x0F);
    lcd_write_nibble((data) & 0x0F);
    _delay_us(40);
}

static void lcd_command(uint8_t cmd) { lcd_write_byte(0, cmd); }
static void lcd_data(uint8_t d) { lcd_write_byte(1, d); }

void lcd_init(void) {
    LCD_RS_DDR |= (1<<LCD_RS_PIN);
    LCD_E_DDR  |= (1<<LCD_E_PIN);
    LCD_DATA_DDR |= (1<<LCD_D4_BIT)|(1<<LCD_D5_BIT)|(1<<LCD_D6_BIT)|(1<<LCD_D7_BIT);

    _delay_ms(40);

    LCD_RS_PORT &= ~(1<<LCD_RS_PIN);
    lcd_write_nibble(0x03); _delay_ms(5);
    lcd_write_nibble(0x03); _delay_us(200);
    lcd_write_nibble(0x03); _delay_us(200);
    lcd_write_nibble(0x02); _delay_us(200);

    lcd_command(0x28); // 4-bit, 2 lines, 5x8
    lcd_command(0x08); // Display off
    lcd_command(0x01); // Clear
    _delay_ms(2);
    lcd_command(0x06); // Entry mode
    lcd_command(0x0C); // Display ON, Cursor OFF
}

void lcd_clear(void) { lcd_command(0x01); _delay_ms(2); }
void lcd_set_cursor(uint8_t col, uint8_t row) {
    uint8_t addr = (row == 0) ? 0x00 : 0x40;
    addr += col;
    lcd_command(0x80 | addr);
}
void lcd_print(const char *s) { while (*s) { lcd_data((uint8_t)*s++); } }

/* ================= DHT11 (replaced with your working style) ================= */
static uint8_t dht11_wait(uint8_t state, uint16_t timeout_us) {
    while ( ((DHT_PIN_RD & (1<<DHT_PIN)) ? 1 : 0) != state ) {
        if (!timeout_us--) return 0;
        _delay_us(1);
    }
    return 1;
}

int dht11_read(uint8_t *out_hum, uint8_t *out_temp) {
    uint8_t bits[5] = {0,0,0,0,0};

    // Host start signal
    DHT_DDR |= (1<<DHT_PIN);      // output
    DHT_PORT &= ~(1<<DHT_PIN);    // pull low >=18ms
    _delay_ms(25);
    DHT_PORT |= (1<<DHT_PIN);     // briefly high
    _delay_us(40);
    DHT_DDR &= ~(1<<DHT_PIN);     // input (release, external pull-up required)

    // Sensor response: ~80us low then ~80us high
    if (!dht11_wait(0, 100)) return -1;
    if (!dht11_wait(1, 100)) return -2;

    // Read 5 bytes, MSB first
    for (uint8_t i=0; i<5; i++) {
        for (uint8_t j=0; j<8; j++) {
            if (!dht11_wait(0, 70)) return -3; // bit start low (~50us)
            if (!dht11_wait(1, 70)) return -3; // high begins
            _delay_us(40); // sample around 40us into high
            if (DHT_PIN_RD & (1<<DHT_PIN)) bits[i] |= (1<<(7-j));
            if (!dht11_wait(0, 100)) return -3; // wait end of bit (go low)
        }
    }

    // Verify checksum
    if ((uint8_t)(bits[0] + bits[1] + bits[2] + bits[3]) != bits[4]) return -5;

    *out_hum  = bits[0];
    *out_temp = bits[2];
    return 0;
}

/* ---------------- HC-SR04 distance ----------------
   Timer1 prescaler 8 -> 0.5 us tick; distance cm ≈ ticks / 116
*/
void timer1_init_for_microsec(void) {
    TCCR1A = 0;
    TCCR1B = (1<<CS11); // prescaler = 8
    TCNT1 = 0;
}

uint16_t hcsr04_get_ticks_timeout(uint16_t max_ticks) {
    // Wait for echo rising edge
    uint16_t t0 = TCNT1;
    while (!(PIND & (1<<SR_ECHO_PIN))) {
        if ((uint16_t)(TCNT1 - t0) > max_ticks) return 0xFFFF; // timeout
    }
    uint16_t start = TCNT1;
    // Wait for echo falling edge
    while ((PIND & (1<<SR_ECHO_PIN))) {
        if ((uint16_t)(TCNT1 - start) > max_ticks) return 0xFFFF;
    }
    uint16_t end = TCNT1;
    return (uint16_t)(end - start);
}

int hcsr04_distance_cm(uint16_t *out_cm) {
    // trigger pulse: high for 10us
    SR_TRIG_DDR |= (1<<SR_TRIG_PIN);
    SR_TRIG_PORT &= ~(1<<SR_TRIG_PIN);
    _delay_us(2);
    SR_TRIG_PORT |= (1<<SR_TRIG_PIN);
    _delay_us(10);
    SR_TRIG_PORT &= ~(1<<SR_TRIG_PIN);

    // wait for echo and measure ticks; timeout ~15ms (30000 ticks)
    uint16_t ticks = hcsr04_get_ticks_timeout(30000);
    if (ticks == 0xFFFF) return -1;

    *out_cm = ticks / 116;
    return 0;
}

/* ---------------- Buzzer beep for duration_ms ---------------- */
void buzzer_beep_ms(uint16_t duration_ms) {
    uint32_t end = duration_ms;
    uint32_t elapsed = 0;
    while (elapsed < end) {
        BUZZER_PORT |= (1<<BUZZER_BIT);
        for (uint16_t t=0; t<200; t+=10) _delay_ms(10);
        BUZZER_PORT &= ~(1<<BUZZER_BIT);
        for (uint16_t t=0; t<100; t+=10) _delay_ms(10);
        elapsed += 300;
    }
}

/* ---------------- Contrast: enable Timer0 PWM on OC0B (PD5) --------------- */
void contrast_pwm_init(uint8_t duty8 /* 0..255 */) {
    CONTRAST_DDR |= (1<<CONTRAST_PIN);
    // Timer0 Fast PWM, non-inverting OC0B (PD5)
    TCCR0A = (1<<WGM01)|(1<<WGM00)|(0<<COM0A1)|(1<<COM0B1);
    TCCR0B = (0<<WGM02) | (1<<CS00); // prescaler = 1
    OCR0B = duty8; // adjust contrast with this value
}

/* ---------------- Utility: integer to string ---------------- */
void itoa_small(int val, char *out) {
    char tmp[8]; int pos=0;
    if (val==0) { out[0] = '0'; out[1]=0; return; }
    if (val<0) { out[pos++]='-'; val = -val; }
    int i=0;
    while (val>0) { tmp[i++] = '0' + (val%10); val/=10; }
    for (int j=i-1;j>=0;j--) out[pos++] = tmp[j];
    out[pos] = 0;
}

/* ---------------- Main program ---------------- */
int main(void) {
    // LCD control pins (outputs)
    LCD_RS_DDR |= (1<<LCD_RS_PIN);
    LCD_E_DDR  |= (1<<LCD_E_PIN);

    // SR_TRIG pin as output low
    SR_TRIG_DDR |= (1<<SR_TRIG_PIN);
    SR_TRIG_PORT &= ~(1<<SR_TRIG_PIN);

    // SR_ECHO pin input
    DDRD &= ~(1<<SR_ECHO_PIN);

    // DHT pin default input
    DHT_DDR &= ~(1<<DHT_PIN);
    DHT_PORT |= (1<<DHT_PIN); // allow pull-up if needed; prefer external 10k to VCC

    // Buzzer pin output low
    BUZZER_DDR |= (1<<BUZZER_BIT);
    BUZZER_PORT &= ~(1<<BUZZER_BIT);

    // initialize contrast PWM
    contrast_pwm_init(120);

    // init Timer1 for microsecond ticks
    timer1_init_for_microsec();

    // init LCD
    lcd_init();
    lcd_clear();

    // startup message
    lcd_set_cursor(0,0); lcd_print("Storage Monitor");
    lcd_set_cursor(0,1); lcd_print("Initializing...");
    _delay_ms(1000);
    lcd_clear();

    uint8_t humidity = 0, temperature = 0;
    uint16_t distance_cm = 0;

    while (1) {
        // Read sensors
        int dht_res = dht11_read(&humidity, &temperature);
        if (dht_res != 0) {
            // optional: display small error indicator
        }

        if (hcsr04_distance_cm(&distance_cm) != 0) {
            distance_cm = 65535;
        }

        // Show on LCD
        char buf[17];
        lcd_clear();
        lcd_set_cursor(0,0);
        char tstr[6], hstr[6];
        itoa_small((int)temperature, tstr);
        itoa_small((int)humidity, hstr);
        lcd_print("T:"); lcd_print(tstr); lcd_print("C ");
        lcd_print("H:"); lcd_print(hstr); lcd_print("%");

        lcd_set_cursor(0,1);
        lcd_print("Fill:");
        char dstr[8];
        if (distance_cm == 65535) {
            lcd_print(" -- cm");
        } else {
            itoa_small((int)distance_cm, dstr);
            lcd_print(" "); lcd_print(dstr); lcd_print(" cm");
        }

        // Alerts
        uint8_t alert = 0;
        if (dht_res==0 && temperature >= TEMP_THRESHOLD_C) {
            alert = 1;
            lcd_clear(); lcd_set_cursor(0,0); lcd_print(SMS_TEMP);
        }
        if (!alert && dht_res==0 && humidity >= HUM_THRESHOLD_PCT) {
            alert = 1;
            lcd_clear(); lcd_set_cursor(0,0); lcd_print(SMS_HUM);
        }
        if (!alert && distance_cm != 65535 && distance_cm <= DIST_THRESHOLD_CM) {
            alert = 1;
            lcd_clear(); lcd_set_cursor(0,0); lcd_print(SMS_FULL);
        }

        if (alert) {
            buzzer_beep_ms(5000);
            _delay_ms(500);
        }

        _delay_ms(2000);
    }

    return 0;
}