clc;
clear;

port = 'COM3';
baud = 921600;

s = serial(port, ...
    'BaudRate', baud, ...
    'DataBits', 8, ...
    'Parity', 'none', ...
    'StopBits', 1, ...
    'Timeout', 2);

fopen(s);
flushinput(s);
flushoutput(s);

disp('Serial opened.');

% ============================================================
% Test 1: Standard Modbus-like frame
% 01 03 00 00 00 02 C4 0B
% ============================================================

tx1 = uint8([hex2dec('01'), hex2dec('03'), ...
             hex2dec('00'), hex2dec('00'), ...
             hex2dec('00'), hex2dec('02'), ...
             hex2dec('C4'), hex2dec('0B')]);

fwrite(s, tx1, 'uint8');

pause(0.05);

rx1 = fread(s, length(tx1), 'uint8')';

disp('Test 1 TX:');
disp(dec2hex(tx1));

disp('Test 1 RX:');
disp(dec2hex(rx1));

if isequal(tx1, uint8(rx1))
    disp('Test 1 PASS: frame echo correct.');
else
    disp('Test 1 FAIL: frame echo mismatch.');
end

% ============================================================
% Test 2: Another frame
% ============================================================

flushinput(s);

tx2 = uint8([hex2dec('11'), hex2dec('06'), ...
             hex2dec('00'), hex2dec('01'), ...
             hex2dec('00'), hex2dec('03'), ...
             hex2dec('9A'), hex2dec('9B')]);

fwrite(s, tx2, 'uint8');

pause(0.05);

rx2 = fread(s, length(tx2), 'uint8')';

disp('Test 2 TX:');
disp(dec2hex(tx2));

disp('Test 2 RX:');
disp(dec2hex(rx2));

if isequal(tx2, uint8(rx2))
    disp('Test 2 PASS: frame echo correct.');
else
    disp('Test 2 FAIL: frame echo mismatch.');
end

% ============================================================
% Test 3: Longer frame
% ============================================================

flushinput(s);

tx3 = uint8(1:32);

fwrite(s, tx3, 'uint8');

pause(0.05);

rx3 = fread(s, length(tx3), 'uint8')';

disp('Test 3 TX:');
disp(dec2hex(tx3));

disp('Test 3 RX:');
disp(dec2hex(rx3));

if isequal(tx3, uint8(rx3))
    disp('Test 3 PASS: long frame echo correct.');
else
    disp('Test 3 FAIL: long frame echo mismatch.');
end

% ============================================================
% Close serial
% ============================================================

fclose(s);
delete(s);
clear s;

disp('Serial closed.');