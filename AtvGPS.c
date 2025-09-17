// main.c - GPS + LCD (baseado no código funcional de temperatura)
// Mostra Lat / Lon no LCD (2 linhas) e no Serial, atualiza a cada 2s.
// Important: do not reassign LCD pins to UART (avoid conflicts).

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/gpio.h"
#include "hardware/spi.h"
#include "font5x7.h"

// ----------------- UART / NMEA (GPS) -----------------
typedef struct {
    uart_inst_t* uart;
    int rx_pin;
    int tx_pin;   // if <0, do not configure TX pin to avoid conflicts with LCD
    const char* name;
} UartCfg;

// Try UART0 (RX=GP1) and UART1 (RX=GP5). Do NOT assign TX pins by default.
static UartCfg UARTS[] = {
    { uart0, 1, -1, "UART0 (RX=GP1)" },
    { uart1, 5, -1, "UART1 (RX=GP5)" },
};
static const int BAUDS[] = { 9600, 4800, 38400, 115200 };

#define NMEA_BUF_SZ 256
static char nmea_line[NMEA_BUF_SZ];
static size_t nmea_idx = 0;

// Convert NMEA ddmm.mmmm to decimal degrees
static float nmea_coord_to_deg(const char *ddmm) {
    if (!ddmm || !*ddmm) return 0.0f;
    double v = atof(ddmm);
    int deg = (int)(v / 100.0);
    double minutes = v - (deg * 100.0);
    return (float)(deg + minutes / 60.0);
}

typedef struct {
    bool valid;
    float lat_deg;
    float lon_deg;
} fix_t;

static void parse_rmc(const char *line, fix_t *fix) {
    char buf[NMEA_BUF_SZ]; strncpy(buf, line, sizeof(buf)); buf[NMEA_BUF_SZ-1]=0;
    char *tok, *save=NULL; int i=0; char stat='V', ns='N', ew='E'; char *lat=NULL, *lon=NULL;
    for (tok=strtok_r(buf,",",&save); tok; tok=strtok_r(NULL,",",&save), i++) {
        if (i==2 && tok[0]) stat = tok[0];
        else if (i==3) lat = tok;
        else if (i==4 && tok[0]) ns = tok[0];
        else if (i==5) lon = tok;
        else if (i==6 && tok[0]) ew = tok[0];
    }
    float la = lat ? nmea_coord_to_deg(lat) : 0.0f;
    float lo = lon ? nmea_coord_to_deg(lon) : 0.0f;
    if (ns=='S') la=-la; if (ew=='W') lo=-lo;
    fix->lat_deg = la; fix->lon_deg = lo;
    fix->valid   = (stat=='A');
}

static void parse_gga(const char *line, fix_t *fix) {
    char buf[NMEA_BUF_SZ]; strncpy(buf, line, sizeof(buf)); buf[NMEA_BUF_SZ-1]=0;
    char *tok, *save=NULL; int i=0; char ns='N', ew='E'; char *lat=NULL, *lon=NULL; int q=0;
    for (tok=strtok_r(buf,",",&save); tok; tok=strtok_r(NULL,",",&save), i++) {
        if (i==2) lat=tok;
        else if (i==3 && tok[0]) ns=tok[0];
        else if (i==4) lon=tok;
        else if (i==5 && tok[0]) ew=tok[0];
        else if (i==6) q=atoi(tok);
    }
    float la = lat ? nmea_coord_to_deg(lat) : 0.0f;
    float lo = lon ? nmea_coord_to_deg(lon) : 0.0f;
    if (ns=='S') la=-la; if (ew=='W') lo=-lo;
    fix->lat_deg = la; fix->lon_deg = lo;
    fix->valid   = (q>0);
}

static bool uart_readline(uart_inst_t* U, char *out, size_t maxlen) {
    while (uart_is_readable(U)) {
        char c = uart_getc(U);
        if (c=='\r') continue;
        if (c=='\n') { out[nmea_idx]='\0'; nmea_idx=0; return true; }
        if (nmea_idx==0 && c!='$') continue;
        if (nmea_idx < maxlen-1) out[nmea_idx++]=c; else nmea_idx=0;
    }
    return false;
}

static void uart_setup(UartCfg cfg, int baud) {
    // Only set pins that are valid (tx_pin may be -1 intentionally)
    uart_init(cfg.uart, baud);
    if (cfg.tx_pin >= 0) gpio_set_function(cfg.tx_pin, GPIO_FUNC_UART);
    gpio_set_function(cfg.rx_pin, GPIO_FUNC_UART);
    uart_set_format(cfg.uart, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(cfg.uart, true);
}

// autodetect: scan UART0/1 and various bauds for ~2s each
static bool autodetect(uart_inst_t** outU, int* out_baud, UartCfg* out_cfg) {
    for (unsigned ui=0; ui<sizeof(UARTS)/sizeof(UARTS[0]); ++ui) {
        for (unsigned bi=0; bi<sizeof(BAUDS)/sizeof(BAUDS[0]); ++bi) {
            UartCfg cfg = UARTS[ui];
            int baud = BAUDS[bi];
            uart_setup(cfg, baud);
            nmea_idx = 0;
            absolute_time_t t0 = get_absolute_time();
            uint32_t lines = 0, dollars = 0;
            // scan ~2s
            while (absolute_time_diff_us(t0, get_absolute_time()) < 2000000) {
                while (uart_is_readable(cfg.uart)) {
                    char c = uart_getc(cfg.uart);
                    if (c=='$') dollars++;
                    if (c=='\n') {
                        if (nmea_idx>0 && nmea_line[0]=='$') lines++;
                        nmea_idx=0;
                    } else if (c!='\r') {
                        if (nmea_idx==0 && c!='$') continue;
                        if (nmea_idx < NMEA_BUF_SZ-1) nmea_line[nmea_idx++]=c; else nmea_idx=0;
                    }
                }
                tight_loop_contents();
            }
            printf("[scan] %s @ %d baud -> $=%lu lines=%lu\n", cfg.name, baud, (unsigned long)dollars, (unsigned long)lines);
            if (lines >= 2) {
                *outU = cfg.uart;
                *out_baud = baud;
                *out_cfg = cfg;
                return true;
            }
        }
    }
    return false;
}

// ----------------- LCD (taken from functional temperature project) -----------------
#define SPI_PORT spi0
#define PIN_SCK   18
#define PIN_MOSI  19
#define PIN_CS    17
#define PIN_DC    4
#define PIN_RST   20
#define PIN_BL    9

#define CMD_SWRESET 0x01
#define CMD_SLPOUT  0x11
#define CMD_DISPON  0x29
#define CMD_COLMOD  0x3A
#define CMD_MADCTL  0x36
#define CMD_CASET   0x2A
#define CMD_RASET   0x2B
#define CMD_RAMWR   0x2C
#define CMD_INVON   0x21
#define CMD_INVOFF  0x20

#define LCD_W 240
#define LCD_H 320
#define X_OFF 0
#define Y_OFF 0
#define MADCTL_VAL 0x00

static inline void cs_lo(){ gpio_put(PIN_CS, 0); }
static inline void cs_hi(){ gpio_put(PIN_CS, 1); }
static inline void dc_cmd(){ gpio_put(PIN_DC, 0); }
static inline void dc_dat(){ gpio_put(PIN_DC, 1); }

static inline void send(const uint8_t* b, size_t n){ spi_write_blocking(SPI_PORT, b, n); }
static inline void cmd(uint8_t c){ cs_lo(); dc_cmd(); send(&c,1); cs_hi(); }
static inline void datN(const uint8_t* d, size_t n){ cs_lo(); dc_dat(); send(d,n); cs_hi(); }

static inline uint16_t C(uint8_t r,uint8_t g,uint8_t b){
  return ((r & 0xF8)<<8) | ((g & 0xFC)<<3) | (b>>3);
}

static void hard_reset(){
  gpio_put(PIN_RST, 0); sleep_ms(40);
  gpio_put(PIN_RST, 1); sleep_ms(160);
}

static void set_window(int x0,int y0,int x1,int y1){
  uint8_t ca[4] = { (uint8_t)((x0+X_OFF)>>8), (uint8_t)(x0+X_OFF),
                    (uint8_t)((x1+X_OFF)>>8), (uint8_t)(x1+X_OFF) };
  uint8_t ra[4] = { (uint8_t)((y0+Y_OFF)>>8), (uint8_t)(y0+Y_OFF),
                    (uint8_t)((y1+Y_OFF)>>8), (uint8_t)(y1+Y_OFF) };
  cmd(CMD_CASET); datN(ca,4);
  cmd(CMD_RASET); datN(ra,4);
  cmd(CMD_RAMWR);
}

static void fill_rect(int x, int y, int w, int h, uint16_t color){
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > LCD_W) w = LCD_W - x;
  if (y + h > LCD_H) h = LCD_H - y;
  if (w <= 0 || h <= 0) return;

  set_window((uint16_t)x, (uint16_t)y, (uint16_t)(x + w - 1), (uint16_t)(y + h - 1));
  uint8_t px[2] = { (uint8_t)(color>>8), (uint8_t)color };
  cs_lo(); dc_dat();
  uint32_t total = (uint32_t)w * h;
  for (uint32_t i=0; i<total; i++) send(px,2);
  cs_hi();
}

static void fill_screen(uint16_t color){
  fill_rect(0, 0, LCD_W, LCD_H, color);
}

// bridge for font header
void tft_fill_rect(int x, int y, int w, int h, uint16_t color){
  fill_rect(x,y,w,h,color);
}

static void init_bus(){
  spi_init(SPI_PORT, 12 * 1000 * 1000); // 12 MHz same as working code
  spi_set_format(SPI_PORT, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);

  gpio_set_function(PIN_SCK,  GPIO_FUNC_SPI);
  gpio_set_function(PIN_MOSI, GPIO_FUNC_SPI);

  gpio_init(PIN_CS);  gpio_set_dir(PIN_CS, GPIO_OUT);  cs_hi();
  gpio_init(PIN_DC);  gpio_set_dir(PIN_DC, GPIO_OUT);  dc_cmd();
  gpio_init(PIN_RST); gpio_set_dir(PIN_RST, GPIO_OUT); gpio_put(PIN_RST, 1);

  gpio_init(PIN_BL);  gpio_set_dir(PIN_BL, GPIO_OUT);
  gpio_put(PIN_BL, 1);
  sleep_ms(60);
}

static void init_st7789_min(){
  hard_reset();
  cmd(CMD_SLPOUT); sleep_ms(120);
  uint8_t colmod = 0x55; // RGB565
  cmd(CMD_COLMOD); datN(&colmod,1);
  uint8_t mad = MADCTL_VAL; cmd(CMD_MADCTL); datN(&mad,1);
  // use same inversion as working temperature code (keep consistent)
  cmd(CMD_INVON);
  cmd(CMD_DISPON); sleep_ms(80);
}

// ----------------- MAIN -----------------
int main() {
    stdio_init_all();
    sleep_ms(1200);

    // initialize LCD first (keeping exactly the working sequence)
    init_bus();
    init_st7789_min();
    uint16_t BLACK = C(0,0,0);
    uint16_t WHITE = C(255,255,255);
    fill_screen(BLACK);

    // detect GPS (autodetect uart/baud)
    printf("== Autodetect NMEA (GPS) ==\n");
    uart_inst_t* U = NULL;
    int baud = 0;
    UartCfg cfg = {0};

    if (!autodetect(&U, &baud, &cfg)) {
        printf("** NMEA not found. Check wiring (GPS TX -> RX), GND, VCC.\n");
        while (true) sleep_ms(1000);
    }

    // reinforce UART setup (rx pin will be configured; tx not configured to avoid lcd conflicts)
    uart_setup(cfg, baud);
    printf(">> Found NMEA on %s @ %d\n", cfg.name, baud);

    fix_t fix = {0};
    absolute_time_t last = get_absolute_time();

    // drawing parameters
    const int scale = 2;
    const int line_spacing = scale;
    const int text_h = FONT5X7_H * scale;
    const int total_h = text_h * 2 + line_spacing;
    const int y_top = (LCD_H - total_h) / 2;
    const int clear_x = 0;
    const int clear_y = y_top - 2;
    const int clear_w = LCD_W;
    const int clear_h = total_h + 4;

    char line1[64], line2[64];

    while (true) {
        // collect NMEA lines
        if (uart_readline(U, nmea_line, NMEA_BUF_SZ)) {
            // print raw NMEA for debug
            printf("%s\n", nmea_line);
            if (!strncmp(nmea_line, "$GPRMC", 6) || !strncmp(nmea_line, "$GNRMC", 6))
                parse_rmc(nmea_line, &fix);
            else if (!strncmp(nmea_line, "$GPGGA", 6) || !strncmp(nmea_line, "$GNGGA", 6))
                parse_gga(nmea_line, &fix);
        }

        // update every 2 seconds
        if (absolute_time_diff_us(last, get_absolute_time()) >= 2000000) {
            last = get_absolute_time();

            snprintf(line1, sizeof(line1), "Lat: %.6f", fix.lat_deg);
            snprintf(line2, sizeof(line2), "Lon: %.6f", fix.lon_deg);

            // serial output for verification
            printf("%s | %s  Fix:%s\n", line1, line2, fix.valid ? "OK" : "NA");

            // clear area (full width) and redraw with draw_bg=1
            tft_fill_rect(clear_x, clear_y, clear_w, clear_h, BLACK);

            int text_w1 = font5x7_measure_utf8(line1, scale);
            int text_w2 = font5x7_measure_utf8(line2, scale);
            int x1 = (LCD_W - text_w1) / 2;
            int x2 = (LCD_W - text_w2) / 2;
            int y1 = y_top;
            int y2 = y_top + text_h + line_spacing;

            // draw with background per glyph to avoid artifacts
            font5x7_draw_text_utf8(line1, x1, y1, scale, WHITE, 1, BLACK);
            font5x7_draw_text_utf8(line2, x2, y2, scale, WHITE, 1, BLACK);
        }

        tight_loop_contents();
    }
    return 0;
}
