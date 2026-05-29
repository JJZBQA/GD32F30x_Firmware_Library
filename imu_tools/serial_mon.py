"""Simple serial monitor."""
import serial, time
ser = serial.Serial('COM8', 115200, timeout=0.1)
time.sleep(2)
ser.reset_input_buffer()
print('Monitoring...')
try:
    while True:
        data = ser.read_all()
        if data:
            print(data.decode('utf-8', errors='replace'), end='', flush=True)
        time.sleep(0.01)
except KeyboardInterrupt:
    pass
ser.close()
