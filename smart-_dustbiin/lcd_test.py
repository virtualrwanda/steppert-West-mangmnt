from RPLCD.i2c import CharLCD
import time

# First LCD at address 0x27 (PCF8574)
lcd1 = CharLCD(i2c_expander='PCF8574', address=0x3f, port=1, cols=16, rows=2)
# Second LCD at address 0x26 (PCF8574)
lcd2 = CharLCD(i2c_expander='PCF8574', address=0x27, port=1, cols=16, rows=2)
# Initialize LCD1
lcd1.clear()
lcd1.write_string("LCD1: Hello")
# Initialize LCD2
lcd2.clear()
lcd2.write_string("LCD2: World")
# Update both
for i in range(5):
    lcd1.cursor_pos = (1, 0)   # second row
    lcd1.write_string(f"Count: {i}   ")

    lcd2.cursor_pos = (1, 0)
    lcd2.write_string(f"Timer: {i*2}   ")

    time.sleep(1)
