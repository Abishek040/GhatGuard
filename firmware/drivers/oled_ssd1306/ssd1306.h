#ifndef SSD1306_H
#define SSD1306_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SSD1306_WIDTH   128U
#define SSD1306_HEIGHT  64U
#define SSD1306_BUF_LEN ((SSD1306_WIDTH * SSD1306_HEIGHT) / 8U)

typedef struct {
    bool    initialized;
    uint8_t fb[SSD1306_BUF_LEN];
} ssd1306_t;

bool ssd1306_init(ssd1306_t *oled);
void ssd1306_clear(ssd1306_t *oled);
void ssd1306_pixel(ssd1306_t *oled, int x, int y, bool on);
void ssd1306_fill_rect(ssd1306_t *oled, int x, int y, int w, int h, bool on);
void ssd1306_draw_hline(ssd1306_t *oled, int x, int y, int w, bool on);
void ssd1306_draw_rect(ssd1306_t *oled, int x, int y, int w, int h, bool on);
void ssd1306_draw_char(ssd1306_t *oled, int x, int y, char c, bool on, uint8_t scale);
void ssd1306_draw_text(ssd1306_t *oled, int x, int y, const char *s, bool on, uint8_t scale);
bool ssd1306_flush(ssd1306_t *oled);

#ifdef __cplusplus
}
#endif

#endif /* SSD1306_H */
