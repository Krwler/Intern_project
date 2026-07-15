clc;
clear;

port = "COM3";
baud = 921600;

s = serialport(port, baud);
s.Timeout = 1;

flush(s);

% ModBus-like frame: 01 03 00 00 00 02 C4 0B
tx_data = uint8([1 3 0 0 0 2 hex2dec('C4') hex2dec('0B')]);

write(s, tx_data, "uint8");

pause(0.2);

n = s.NumBytesAvailable;

if n > 0
    rx_data = read(s, n, "uint8");

    disp("TX data:");
    disp(dec2hex(tx_data));

    disp("RX data:");
    disp(dec2hex(rx_data));

    if length(rx_data) == length(tx_data) && all(rx_data == tx_data)
        disp("Frame echo test passed.");
    else
        disp("Frame echo test failed.");
    end
else
    disp("No data received.");
end

clear s;