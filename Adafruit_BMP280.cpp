/*!
 *  @file Adafruit_BMP280.cpp
 *
 *  This is a library for the BMP280 orientation sensor
 *
 *  Designed specifically to work with the Adafruit BMP280 Sensor.
 *
 *  Pick one up today in the adafruit shop!
 *  ------> https://www.adafruit.com/product/2651
 *
 *  These sensors use I2C to communicate, 2 pins are required to interface.
 *
 *  Adafruit invests time and resources providing this open source code,
 *  please support Adafruit andopen-source hardware by purchasing products
 *  from Adafruit!
 *
 *  K.Townsend (Adafruit Industries)
 *
 *  MIT license, see LICENSE.txt for more information
 */

#include <Adafruit_BMP280.h>

/*!
 * @brief  BMP280 constructor using i2c
 * @param  *theWire
 *         optional wire
 */
Adafruit_BMP280::Adafruit_BMP280(TwoWire *theWire) {
  _wire = theWire;
  temp_sensor = new Adafruit_BMP280_Temp(this);
  pressure_sensor = new Adafruit_BMP280_Pressure(this);
}

/*!
 * @brief  BMP280 constructor using hardware SPI
 * @param  cspin
 *         cs pin number
 * @param  theSPI
 *         optional SPI object
 */
Adafruit_BMP280::Adafruit_BMP280(int8_t cspin, SPIClass *theSPI) {
  spi_dev = new Adafruit_SPIDevice(cspin, 1000000, SPI_BITORDER_MSBFIRST,
                                   SPI_MODE0, theSPI);
  temp_sensor = new Adafruit_BMP280_Temp(this);
  pressure_sensor = new Adafruit_BMP280_Pressure(this);
}

/*!
 * @brief  BMP280 constructor using bitbang SPI
 * @param  cspin
 *         The pin to use for CS/SSEL.
 * @param  mosipin
 *         The pin to use for MOSI.
 * @param  misopin
 *         The pin to use for MISO.
 * @param  sckpin
 *         The pin to use for SCK.
 */
Adafruit_BMP280::Adafruit_BMP280(int8_t cspin, int8_t mosipin, int8_t misopin,
                                 int8_t sckpin) {
  spi_dev = new Adafruit_SPIDevice(cspin, sckpin, misopin, mosipin);
  temp_sensor = new Adafruit_BMP280_Temp(this);
  pressure_sensor = new Adafruit_BMP280_Pressure(this);
}

Adafruit_BMP280::~Adafruit_BMP280(void) {
  if (spi_dev)
    delete spi_dev;
  if (i2c_dev)
    delete i2c_dev;
  if (temp_sensor)
    delete temp_sensor;
  if (pressure_sensor)
    delete pressure_sensor;
}

/*!
 *  Initialises the sensor.
 *  @param addr
 *         The I2C address to use (default = 0x77)
 *  @param chipid
 *         The expected chip ID (used to validate connection).
 *  @return True if the init was successful, otherwise false.
 */
bool Adafruit_BMP280::begin(uint8_t addr, uint8_t chipid) {
  _sensorID = 0;
  _calibrated = false;
  _samplingValid = false;

  if (spi_dev == NULL) {
    // I2C mode
    if (i2c_dev)
      delete i2c_dev;
    i2c_dev = new Adafruit_I2CDevice(addr, _wire);
    if (!i2c_dev->begin())
      return false;
  } else {
    // SPI mode
    if (!spi_dev->begin())
      return false;
  }

  // Keep an unexpected chip ID available through sensorID() for diagnostics.
  byte id;
  if (!readBytes(BMP280_REGISTER_CHIPID, &id, 1))
    return false;
  _sensorID = id;
  if (id != chipid || !readCoefficients())
    return false;

  _calibrated = true;
  setSampling();
  if (!_samplingValid) {
    _calibrated = false;
    return false;
  }
  delay(100);
  return true;
}

/*!
 * Sets the sampling config for the device. A failed write invalidates
 * readings until setSampling() or begin() succeeds.
 * @param mode
 *        The operating mode of the sensor.
 * @param tempSampling
 *        The sampling scheme for temp readings.
 * @param pressSampling
 *        The sampling scheme for pressure readings.
 * @param filter
 *        The filtering mode to apply (if any).
 * @param duration
 *        The sampling duration.
 */
void Adafruit_BMP280::setSampling(sensor_mode mode,
                                  sensor_sampling tempSampling,
                                  sensor_sampling pressSampling,
                                  sensor_filter filter,
                                  standby_duration duration) {
  if (!_calibrated)
    return;
  _measReg.mode = mode;
  _measReg.osrs_t = tempSampling;
  _measReg.osrs_p = pressSampling;

  _configReg.filter = filter;
  _configReg.t_sb = duration;

  _samplingValid = write8(BMP280_REGISTER_CONFIG, _configReg.get()) &&
                   write8(BMP280_REGISTER_CONTROL, _measReg.get());
}

bool Adafruit_BMP280::write8(byte reg, byte value) {
  byte buffer[] = {reg, value};
  if (i2c_dev)
    return i2c_dev->write(buffer, 2);
  buffer[0] &= ~0x80;
  return spi_dev && spi_dev->write(buffer, 2);
}

bool Adafruit_BMP280::readBytes(byte reg, byte *buffer, size_t length) {
  if (i2c_dev)
    return i2c_dev->write_then_read(&reg, 1, buffer, length);
  reg |= 0x80;
  return spi_dev && spi_dev->write_then_read(&reg, 1, buffer, length);
}

bool Adafruit_BMP280::readADC(byte reg, int32_t &value) {
  byte buffer[3];
  if (!_samplingValid || !readBytes(reg, buffer, sizeof(buffer)))
    return false;
  value =
      (int32_t(buffer[0]) << 12) | (int32_t(buffer[1]) << 4) | (buffer[2] >> 4);
  return true;
}

bool Adafruit_BMP280::readCoefficients() {
  // The twelve little-endian calibration words are contiguous (0x88-0x9F).
  byte buffer[24];
  if (!readBytes(BMP280_REGISTER_DIG_T1, buffer, sizeof(buffer)))
    return false;
  auto coefficient = [&buffer](byte reg) -> uint16_t {
    byte offset = reg - BMP280_REGISTER_DIG_T1;
    return buffer[offset] | (uint16_t(buffer[offset + 1]) << 8);
  };
  _bmp280_calib.dig_T1 = coefficient(BMP280_REGISTER_DIG_T1);
  _bmp280_calib.dig_T2 = coefficient(BMP280_REGISTER_DIG_T2);
  _bmp280_calib.dig_T3 = coefficient(BMP280_REGISTER_DIG_T3);
  _bmp280_calib.dig_P1 = coefficient(BMP280_REGISTER_DIG_P1);
  _bmp280_calib.dig_P2 = coefficient(BMP280_REGISTER_DIG_P2);
  _bmp280_calib.dig_P3 = coefficient(BMP280_REGISTER_DIG_P3);
  _bmp280_calib.dig_P4 = coefficient(BMP280_REGISTER_DIG_P4);
  _bmp280_calib.dig_P5 = coefficient(BMP280_REGISTER_DIG_P5);
  _bmp280_calib.dig_P6 = coefficient(BMP280_REGISTER_DIG_P6);
  _bmp280_calib.dig_P7 = coefficient(BMP280_REGISTER_DIG_P7);
  _bmp280_calib.dig_P8 = coefficient(BMP280_REGISTER_DIG_P8);
  _bmp280_calib.dig_P9 = coefficient(BMP280_REGISTER_DIG_P9);
  return true;
}

/*!
 * Reads the temperature from the device.
 * @return The temperature in degrees Celsius, or NAN if unavailable.
 */
float Adafruit_BMP280::readTemperature() {
  // A skipped channel returns 0x80000, also a possible ADC reading.
  // Use the sampling settings to distinguish the two.
  int32_t adc_T;
  if (_measReg.osrs_t == SAMPLING_NONE ||
      !readADC(BMP280_REGISTER_TEMPDATA, adc_T))
    return NAN;

  // Promote before multiplying. Even a 16-bit delta can overflow a signed
  // 32-bit intermediate when squared. Preserve the data sheet's rounding.
  const int64_t delta = (adc_T >> 4) - _bmp280_calib.dig_T1;
  int32_t var1 =
      (((adc_T >> 3) - 2LL * _bmp280_calib.dig_T1) * _bmp280_calib.dig_T2) >>
      11;
  int32_t var2 = (((delta * delta) >> 12) * _bmp280_calib.dig_T3) >> 14;

  t_fine = var1 + var2;

  float T = (t_fine * 5 + 128) >> 8;
  return T / 100;
}

/*!
 * Reads the barometric pressure from the device.
 * @return Barometric pressure in Pa, or NAN if unavailable.
 */
float Adafruit_BMP280::readPressure() {
  int64_t var1, var2, p;
  if (_measReg.osrs_p == SAMPLING_NONE)
    return NAN;

  // Pressure compensation requires a fresh t_fine from readTemperature().
  float temperature = readTemperature();
  int32_t adc_P;
  if (isnan(temperature) || !readADC(BMP280_REGISTER_PRESSUREDATA, adc_P))
    return NAN;

  // Several calibration terms may be negative. Multiplication by a power
  // of two preserves the scale without left-shifting a negative value.
  var1 = (int64_t)t_fine - 128000;
  var2 = var1 * var1 * _bmp280_calib.dig_P6;
  var2 += var1 * _bmp280_calib.dig_P5 * (1LL << 17);
  var2 += _bmp280_calib.dig_P4 * (1LL << 35);
  var1 = ((var1 * var1 * _bmp280_calib.dig_P3) >> 8) +
         var1 * _bmp280_calib.dig_P2 * (1LL << 12);

  // Guard the remaining products against corrupt calibration data.
  var1 += 1LL << 47;
  const uint16_t p1 = _bmp280_calib.dig_P1;
  if (!p1 || var1 > INT64_MAX / p1 || var1 < INT64_MIN / p1)
    return NAN;
  var1 = (var1 * p1) >> 33;

  p = (1048576 - adc_P) * (1LL << 31) - var2;
  if (!var1 || p > INT64_MAX / 3125 || p < INT64_MIN / 3125)
    return NAN;
  p = (p * 3125) / var1;

  // Leave 16 bits for dig_P9 when squaring the scaled pressure.
  const int64_t scaled = p >> 13;
  if (scaled < -(1LL << 24) || scaled > (1LL << 24))
    return NAN;
  var1 = (_bmp280_calib.dig_P9 * scaled * scaled) >> 25;
  var2 = (_bmp280_calib.dig_P8 * p) >> 19;

  p = ((p + var1 + var2) >> 8) + (int64_t)_bmp280_calib.dig_P7 * 16;
  return (float)p / 256;
}

/*!
 * @brief Calculates the approximate altitude using barometric pressure and the
 * supplied sea level hPa as a reference.
 * @param seaLevelhPa
 *        The current hPa at sea level.
 * @return The approximate altitude above sea level in meters.
 */
float Adafruit_BMP280::readAltitude(float seaLevelhPa) {
  float altitude;

  float pressure = readPressure(); // in Si units for Pascal
  pressure /= 100;

  altitude = 44330 * (1.0 - pow(pressure / seaLevelhPa, 0.1903));

  return altitude;
}

/*!
 * Calculates the pressure at sea level (QNH) from the specified altitude,
 * and atmospheric pressure (QFE).
 * @param  altitude      Altitude in m
 * @param  atmospheric   Atmospheric pressure in hPa
 * @return The approximate pressure in hPa
 */
float Adafruit_BMP280::seaLevelForAltitude(float altitude, float atmospheric) {
  // Equation taken from BMP180 datasheet (page 17):
  // http://www.adafruit.com/datasheets/BST-BMP180-DS000-09.pdf

  // Note that using the equation from wikipedia can give bad results
  // at high altitude.  See this thread for more information:
  // http://forums.adafruit.com/viewtopic.php?f=22&t=58064
  return atmospheric / pow(1.0 - (altitude / 44330.0), 5.255);
}

/*!
    @brief  calculates the boiling point  of water by a given pressure
    @param pressure pressure in hPa
    @return temperature in °C
*/

float Adafruit_BMP280::waterBoilingPoint(float pressure) {
  // Magnusformular for calculation of the boiling point of water at a given
  // pressure
  return (234.175 * log(pressure / 6.1078)) /
         (17.08085 - log(pressure / 6.1078));
}

/*!
    @brief  Take a new measurement (only possible in forced mode)
    @return true if successful, otherwise false
 */
bool Adafruit_BMP280::takeForcedMeasurement() {
  if (!_samplingValid || _measReg.mode != MODE_FORCED ||
      !write8(BMP280_REGISTER_CONTROL, _measReg.get()))
    return false;

  // Even with both channels at x16 the conversion takes under 100 ms
  // (BMP280 data sheet, section 3.8). Also bound a stuck measuring bit.
  for (uint8_t poll = 0; poll < 100; ++poll) {
    delay(1);
    byte status;
    if (!readBytes(BMP280_REGISTER_STATUS, &status, 1))
      return false;
    if (!(status & 0x08))
      return true;
  }
  return false;
}

/*!
 *  @brief  Resets the chip via soft reset
 */
void Adafruit_BMP280::reset(void) {
  write8(BMP280_REGISTER_SOFTRESET, MODE_SOFT_RESET_CODE);
}

/*!
 *   Returns Sensor ID for diagnostics
 *   @returns 0x61 for BME680, 0x60 for BME280, 0x56, 0x57, 0x58 for BMP280
 */
uint8_t Adafruit_BMP280::sensorID(void) { return _sensorID; };

/*!
    @brief  Gets the most recent sensor event from the hardware status register.
    @return Sensor status as a byte, or 0xFF on a bus error.
 */
uint8_t Adafruit_BMP280::getStatus(void) {
  byte status;
  return readBytes(BMP280_REGISTER_STATUS, &status, 1) ? status : 0xFF;
}

/*!
    @brief  Gets an Adafruit Unified Sensor object for the temp sensor component
    @return Adafruit_Sensor pointer to temperature sensor
 */
Adafruit_Sensor *Adafruit_BMP280::getTemperatureSensor(void) {
  return temp_sensor;
}

/*!
    @brief  Gets an Adafruit Unified Sensor object for the pressure sensor
   component
    @return Adafruit_Sensor pointer to pressure sensor
 */
Adafruit_Sensor *Adafruit_BMP280::getPressureSensor(void) {
  return pressure_sensor;
}

/**************************************************************************/
/*!
    @brief  Gets the sensor_t data for the BMP280's temperature sensor
*/
/**************************************************************************/
void Adafruit_BMP280_Temp::getSensor(sensor_t *sensor) {
  /* Clear the sensor_t object */
  memset(sensor, 0, sizeof(sensor_t));

  /* Insert the sensor name in the fixed length char array */
  strncpy(sensor->name, "BMP280", sizeof(sensor->name) - 1);
  sensor->name[sizeof(sensor->name) - 1] = 0;
  sensor->version = 1;
  sensor->sensor_id = _sensorID;
  sensor->type = SENSOR_TYPE_AMBIENT_TEMPERATURE;
  sensor->min_delay = 0;
  sensor->min_value = -40.0; /* Temperature range -40 ~ +85 C  */
  sensor->max_value = +85.0;
  sensor->resolution = 0.01; /*  0.01 C */
}

/**************************************************************************/
/*!
    @brief  Gets the temperature as a standard sensor event
    @param  event Sensor event object that will be populated
    @returns True if the reading is available, false otherwise.
*/
/**************************************************************************/
bool Adafruit_BMP280_Temp::getEvent(sensors_event_t *event) {
  /* Clear the event */
  memset(event, 0, sizeof(sensors_event_t));

  event->version = sizeof(sensors_event_t);
  event->sensor_id = _sensorID;
  event->type = SENSOR_TYPE_AMBIENT_TEMPERATURE;
  event->timestamp = millis();
  event->temperature = _theBMP280->readTemperature();
  return !isnan(event->temperature);
}

/**************************************************************************/
/*!
    @brief  Gets the sensor_t data for the BMP280's pressure sensor
*/
/**************************************************************************/
void Adafruit_BMP280_Pressure::getSensor(sensor_t *sensor) {
  /* Clear the sensor_t object */
  memset(sensor, 0, sizeof(sensor_t));

  /* Insert the sensor name in the fixed length char array */
  strncpy(sensor->name, "BMP280", sizeof(sensor->name) - 1);
  sensor->name[sizeof(sensor->name) - 1] = 0;
  sensor->version = 1;
  sensor->sensor_id = _sensorID;
  sensor->type = SENSOR_TYPE_PRESSURE;
  sensor->min_delay = 0;
  sensor->min_value = 300.0; /* 300 ~ 1100 hPa  */
  sensor->max_value = 1100.0;
  sensor->resolution = 0.012; /* 0.12 hPa relative */
}

/**************************************************************************/
/*!
    @brief  Gets the pressure as a standard sensor event
    @param  event Sensor event object that will be populated
    @returns True if the reading is available, false otherwise.
*/
/**************************************************************************/
bool Adafruit_BMP280_Pressure::getEvent(sensors_event_t *event) {
  /* Clear the event */
  memset(event, 0, sizeof(sensors_event_t));

  event->version = sizeof(sensors_event_t);
  event->sensor_id = _sensorID;
  event->type = SENSOR_TYPE_PRESSURE;
  event->timestamp = millis();
  event->pressure = _theBMP280->readPressure() / 100; // convert Pa to hPa
  return !isnan(event->pressure);
}
