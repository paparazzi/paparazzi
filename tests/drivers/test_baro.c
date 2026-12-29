/*
 * This file is part of Paparazzi.
 * Released under the GNU General Public License, version 2 or later.
 * See COPYING for details.
 */

/*
 * Barometer compensation and decoding against the datasheet formulas.
 * The driver .c files are included; the bus functions are stubs.
 */

#include "tap.h"
#include <math.h>
#include "mcu_periph/i2c.h"
#include "mcu_periph/spi.h"

bool i2c_transmit(struct i2c_periph *p, struct i2c_transaction *t, uint8_t a, uint8_t l)
{ (void)p; (void)a; (void)l; t->status = I2CTransPending; return true; }
bool i2c_transceive(struct i2c_periph *p, struct i2c_transaction *t, uint8_t a, uint8_t lw, uint16_t lr)
{ (void)p; (void)a; (void)lw; (void)lr; t->status = I2CTransPending; return true; }
bool spi_submit(struct spi_periph *p, struct spi_transaction *t)
{ (void)p; t->status = SPITransPending; return true; }

#include "peripherals/ms5611.c"
#include "peripherals/bmp280.c"
#include "peripherals/mpl3115.c"

/* MS5611-01BA03 p.7-8, integer arithmetic with 2^31 = 2147483648 */
static void ms5611_ref(const uint16_t *c, uint32_t d1, uint32_t d2, int64_t *temp, int64_t *p)
{
  int64_t dt = (int64_t)d2 - (int64_t)c[5] * 256;
  int64_t t = 2000 + dt * c[6] / 8388608;
  int64_t off = (int64_t)c[2] * 65536 + (int64_t)c[4] * dt / 128;
  int64_t sens = (int64_t)c[1] * 32768 + (int64_t)c[3] * dt / 256;
  if (t < 2000) {
    int64_t t2 = dt * dt / 2147483648LL;
    int64_t off2 = 5 * (t - 2000) * (t - 2000) / 2;
    int64_t sens2 = 5 * (t - 2000) * (t - 2000) / 4;
    if (t < -1500) {
      off2 += 7 * (t + 1500) * (t + 1500);
      sens2 += 11 * (t + 1500) * (t + 1500) / 2;
    }
    t -= t2;
    off -= off2;
    sens -= sens2;
  }
  *temp = t;
  *p = ((int64_t)d1 * sens / 2097152 - off) / 32768;
}

static void test_ms5611(void)
{
  /* datasheet example (20.07 degC, 1000.09 mbar) */
  struct Ms5611Data ms = { .c = { 0, 40127, 36924, 23317, 23282, 33464, 28312, 0 } };
  ms.d1 = 9085466;
  ms.d2 = 8569150;
  ok(ms5611_calc(&ms) && ms.temperature == 2007 && ms.pressure == 100009,
     "MS5611 datasheet example: %d (2007), %u (100009)", ms.temperature, ms.pressure);

  /* cold: about 3 and -13 degC, second-order correction lowers the temperature */
  const uint32_t d2s[] = { 8063084, 7900000 };
  for (int i = 0; i < 2; i++) {
    int64_t t, p;
    ms.d2 = d2s[i];
    ms5611_ref(ms.c, ms.d1, ms.d2, &t, &p);
    ok(ms5611_calc(&ms) && ms.temperature == t && ms.pressure == p,
       "MS5611 below 20 degC: %d (%d), %u (%d)", ms.temperature, (int)t, ms.pressure, (int)p);
  }

  /* MS5607-02BA03 example (20.00 degC, 1100.02 mbar), then cold: T2 = dT^2/2^31 */
  struct Ms5611Data ms7 = { .c = { 0, 46372, 43981, 29059, 27842, 31553, 28165, 0 } };
  ms7.d1 = 6465444;
  ms7.d2 = 8077636;
  ok(ms5607_calc(&ms7) && ms7.temperature == 2000 && ms7.pressure == 110002,
     "MS5607 datasheet example: %d (2000), %u (110002)", ms7.temperature, ms7.pressure);
  ms7.d2 = 7600000;
  int64_t dt = (int64_t)ms7.d2 - (int64_t)ms7.c[5] * 256;
  int64_t t = 2000 + dt * ms7.c[6] / 8388608 - dt * dt / 2147483648LL;
  ok(ms5607_calc(&ms7) && ms7.temperature == t, "MS5607 below 20 degC: %d (%d)", ms7.temperature, (int)t);
}

/* BST-BMP280-DS001 sec. 8.1, double precision */
static void bmp280_ref(const struct bmp280_reg_calib_data_t *c, int32_t adc_t, int32_t adc_p, double *t, double *p)
{
  double v1 = (adc_t / 16384.0 - c->dig_t1 / 1024.0) * c->dig_t2;
  double v2 = (adc_t / 131072.0 - c->dig_t1 / 8192.0);
  v2 = v2 * v2 * c->dig_t3;
  double t_fine = (int32_t)(v1 + v2);
  *t = (v1 + v2) / 5120.0;
  v1 = t_fine / 2.0 - 64000.0;
  v2 = v1 * v1 * c->dig_p6 / 32768.0;
  v2 = v2 + v1 * c->dig_p5 * 2.0;
  v2 = v2 / 4.0 + c->dig_p4 * 65536.0;
  v1 = (c->dig_p3 * v1 * v1 / 524288.0 + c->dig_p2 * v1) / 524288.0;
  v1 = (1.0 + v1 / 32768.0) * c->dig_p1;
  double pr = 1048576.0 - adc_p;
  pr = (pr - v2 / 4096.0) * 6250.0 / v1;
  v1 = c->dig_p9 * pr * pr / 2147483648.0;
  v2 = pr * c->dig_p8 / 32768.0;
  *p = pr + (v1 + v2 + c->dig_p7) / 16.0;
}

static void test_bmp280(void)
{
  /* datasheet sec. 3.12 trimming values */
  struct bmp280_t bmp = { .calib = { 27504, 26435, -1000, 36477, -10685, 3024, 2855, 140, -7, 15500, -14600, 6000, 0 } };
  bmp.raw_pressure = 415148;
  bmp.raw_temperature = 519888;
  compensate_temperature(&bmp);
  compensate_pressure(&bmp);
  ok(fabsf(bmp.temperature - 25.08f) < 0.01f && fabsf(bmp.pressure - 100653.27f) < 0.05f,
     "BMP280 datasheet example: %.2f degC (25.08), %.2f Pa (100653.27)", bmp.temperature, bmp.pressure);

  /* away from 25 degC, where dig_P6 matters */
  const int32_t adc_t[] = { 470000, 430000, 560000 };
  for (int i = 0; i < 3; i++) {
    double t, p;
    bmp.raw_temperature = adc_t[i];
    bmp280_ref(&bmp.calib, adc_t[i], bmp.raw_pressure, &t, &p);
    compensate_temperature(&bmp);
    compensate_pressure(&bmp);
    ok(fabs(bmp.temperature - t) < 0.01 && fabs(bmp.pressure - p) < 0.05,
       "BMP280 at %.1f degC: %.2f Pa (%.2f)", t, bmp.pressure, p);
  }
}

static void mpl3115_decode(struct Mpl3115 *mpl, uint8_t b1, uint8_t b2, uint8_t b3, uint8_t b4, uint8_t b5)
{
  mpl->initialized = true;
  mpl->trans.status = I2CTransSuccess;
  mpl->trans.buf[0] = 1 << 2;
  mpl->trans.buf[1] = b1;
  mpl->trans.buf[2] = b2;
  mpl->trans.buf[3] = b3;
  mpl->trans.buf[4] = b4;
  mpl->trans.buf[5] = b5;
  mpl3115_event(mpl);
}

static void test_mpl3115(void)
{
  struct Mpl3115 mpl = { 0 };
  /* MPL3115A2 sec. 7.1: pressure Q18.2 Pa, altitude Q16.4 m and temperature Q8.4 degC, two's complement */
  mpl3115_decode(&mpl, 0x62, 0xF3, 0x50, 0x19, 0x40);   /* 101325.25 Pa, 25.25 degC */
  ok(mpl.pressure == 405301 && mpl.temperature == 404, "MPL3115 pressure %u/4 Pa, %d/16 degC", mpl.pressure, mpl.temperature);
  mpl3115_decode(&mpl, 0x62, 0xF3, 0x50, 0xFB, 0x00);   /* -5 degC */
  ok(mpl.temperature == -80, "MPL3115 temperature -5 degC: %d/16", mpl.temperature);
  mpl.alt_mode = true;
  mpl3115_decode(&mpl, 0xFF, 0xF6, 0x80, 0x00, 0x00);   /* -9.5 m */
  ok(mpl.altitude == -9.5f, "MPL3115 altitude -9.5 m: %f", mpl.altitude);
  mpl3115_decode(&mpl, 0x01, 0x2C, 0x40, 0x00, 0x00);   /* 300.25 m */
  ok(mpl.altitude == 300.25f, "MPL3115 altitude 300.25 m: %f", mpl.altitude);
}

int main(void)
{
  plan(13);
  test_ms5611();
  test_bmp280();
  test_mpl3115();
  done_testing();
}
