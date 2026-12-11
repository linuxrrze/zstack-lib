#ifndef ds18b20_h
#define ds18b20_h

/*
 * ZCL "invalid measurement" value for the temperature cluster (0x8000).
 * readTemperature() returns it when no sensor answers, the scratchpad
 * fails its CRC, or the conversion times out.
 */
#define DS18B20_INVALID_TEMPERATURE ((int16)0x8000)

/* Returns temperature in 0.01 degC, or DS18B20_INVALID_TEMPERATURE on error. */
int16 readTemperature(void);

#endif
