clc;
clear;

port = "COM3";
baud = 921600;

s = serialport(port, baud);
s.Timeout = 1;

flush(s);

tx_data = uint8('123456');
write(s, tx_data, "uint8");

pause(0.2);

n = s.NumBytesAvailable;

if n > 0
    rx_data = read(s, n, "uint8");
    disp("Received:");
    disp(char(rx_data));
else
    disp("No data received.");
end

clear s;