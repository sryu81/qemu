avr_ss = ss.source_set()
avr_ss.add(files('boot.c'))
avr_ss.add(when: 'CONFIG_AVR_ATMEGA_MCU', if_true: files('atmega.c'))
avr_ss.add(when: 'CONFIG_ARDUINO', if_true: files('arduino.c'))
avr_ss.add(when: 'CONFIG_ALSU', if_true: files('alsu.c'))

hw_arch += {'avr': avr_ss}
