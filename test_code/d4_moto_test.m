clear;
clc;

PORT    = "COM3";
BAUD    = 921600;
SLAVE   = uint8(1);
TIMEOUT = 1.0;

s = serialport(PORT, BAUD, ...
    "DataBits", 8, ...
    "StopBits", 1, ...
    "Parity", "none", ...
    "Timeout", TIMEOUT);

flush(s);
pause(0.1);

R       = 1.0;
L       = 0.5;
J       = 0.1;
B       = 0.01;
KT      = 0.1;
KE      = 0.1;
VA      = 12.0;
TL      = 0.0;
delta_t = 0.001;

fprintf("D4 DC motor model test\n");
fprintf("Port: %s, Baud: %d\n\n", PORT, BAUD);

fprintf("Writing motor parameters...\n");

writeQ16(s, SLAVE, hex2dec("0002"), R);
writeQ16(s, SLAVE, hex2dec("0004"), L);
writeQ16(s, SLAVE, hex2dec("0006"), J);
writeQ16(s, SLAVE, hex2dec("0008"), B);
writeQ16(s, SLAVE, hex2dec("000A"), KT);
writeQ16(s, SLAVE, hex2dec("000C"), KE);
writeQ16(s, SLAVE, hex2dec("000E"), VA);
writeQ16(s, SLAVE, hex2dec("0010"), TL);

deltaTRaw = round(delta_t * 65536);

if deltaTRaw < 1 || deltaTRaw > 65535
    error("delta_t exceeds the valid Q0.16 range.");
end

fc06Write(s, SLAVE, hex2dec("0016"), deltaTRaw);

fprintf("Motor parameters written successfully.\n");

fprintf("Resetting motor model...\n");
fc06Write(s, SLAVE, hex2dec("0000"), hex2dec("0002"));
pause(0.05);

resetValues = fc03Read(s, SLAVE, hex2dec("0012"), 4);

resetCurrent = q16Decode(resetValues(1), resetValues(2));
resetSpeed   = q16Decode(resetValues(3), resetValues(4));

fprintf("Current after reset: %.6f A\n", resetCurrent);
fprintf("Speed after reset:   %.6f rad/s\n\n", resetSpeed);

fprintf("Starting motor model...\n");
fc06Write(s, SLAVE, hex2dec("0000"), hex2dec("0001"));

sampleCount = 100;
sampleDelay = 0.05;

timeData    = zeros(sampleCount, 1);
currentData = zeros(sampleCount, 1);
speedData   = zeros(sampleCount, 1);
statusData  = zeros(sampleCount, 1, "uint16");

t0 = tic;

for k = 1:sampleCount
    motorValues = fc03Read(s, SLAVE, hex2dec("0012"), 4);
    statusValue = fc03Read(s, SLAVE, hex2dec("0001"), 1);

    timeData(k) = toc(t0);

    currentData(k) = q16Decode( ...
        motorValues(1), motorValues(2));

    speedData(k) = q16Decode( ...
        motorValues(3), motorValues(4));

    statusData(k) = statusValue(1);

    fprintf( ...
        "%3d: time = %.3f s, current = %.6f A, speed = %.6f rad/s\n", ...
        k, timeData(k), currentData(k), speedData(k));

    pause(sampleDelay);
end

fc06Write(s, SLAVE, hex2dec("0000"), hex2dec("0000"));

finalStatus = statusData(end);

busyFlag      = bitget(finalStatus, 1);
doneFlag      = bitget(finalStatus, 2);
divZeroFlag   = bitget(finalStatus, 3);
saturationFlag = bitget(finalStatus, 4);

fprintf("\nFinal status: 0x%04X\n", finalStatus);
fprintf("Busy:       %d\n", busyFlag);
fprintf("Done:       %d\n", doneFlag);
fprintf("Divide zero:%d\n", divZeroFlag);
fprintf("Saturation: %d\n", saturationFlag);

if max(abs(currentData - currentData(1))) > 1e-4
    fprintf("Current result: PASS\n");
else
    fprintf("Current result: FAIL - current did not change\n");
end

if max(abs(speedData - speedData(1))) > 1e-4
    fprintf("Speed result: PASS\n");
else
    fprintf("Speed result: FAIL - speed did not change\n");
end

if divZeroFlag == 0 && saturationFlag == 0
    fprintf("Model status: PASS\n");
else
    fprintf("Model status: FAIL\n");
end

figure;
plot(timeData, currentData, "LineWidth", 1.5);
grid on;
xlabel("Time (s)");
ylabel("Current (A)");
title("DC Motor Armature Current");

figure;
plot(timeData, speedData, "LineWidth", 1.5);
grid on;
xlabel("Time (s)");
ylabel("Speed (rad/s)");
title("DC Motor Speed");

clear s;


function writeQ16(s, slave, startAddress, value)

    scaledValue = round(value * 65536);

    if scaledValue < -2147483648 || scaledValue > 2147483647
        error("Q16.16 value is outside the 32-bit range.");
    end

    rawValue = mod(scaledValue, 2^32);

    highWord = floor(rawValue / 65536);
    lowWord  = mod(rawValue, 65536);

    fc06Write(s, slave, startAddress, highWord);
    fc06Write(s, slave, startAddress + 1, lowWord);
end


function value = q16Decode(highWord, lowWord)

    rawValue = double(highWord) * 65536 + double(lowWord);

    if rawValue >= 2^31
        rawValue = rawValue - 2^32;
    end

    value = rawValue / 65536;
end


function fc06Write(s, slave, address, value)

    address = uint16(address);
    value   = uint16(value);

    request = uint8([
        slave, ...
        6, ...
        bitshift(address, -8), ...
        bitand(address, 255), ...
        bitshift(value, -8), ...
        bitand(value, 255)
    ]);

    request = appendCRC(request);

    flush(s);
    write(s, request, "uint8");

    response = readExact(s, 8, 1.0);

    validateCRC(response);

    if ~isequal(response, request)
        error("FC06 response does not match the request.");
    end
end


function values = fc03Read(s, slave, startAddress, quantity)

    startAddress = uint16(startAddress);
    quantity     = uint16(quantity);

    request = uint8([
        slave, ...
        3, ...
        bitshift(startAddress, -8), ...
        bitand(startAddress, 255), ...
        bitshift(quantity, -8), ...
        bitand(quantity, 255)
    ]);

    request = appendCRC(request);

    flush(s);
    write(s, request, "uint8");

    header = readExact(s, 3, 1.0);

    if header(1) ~= slave
        error("Incorrect slave address in FC03 response.");
    end

    if header(2) == bitor(uint8(3), uint8(128))
        tail = readExact(s, 2, 1.0);
        response = [header, tail];

        validateCRC(response);

        error("Modbus exception code: 0x%02X", response(3));
    end

    if header(2) ~= 3
        error("Incorrect function code in FC03 response.");
    end

    byteCount = double(header(3));
    tail = readExact(s, byteCount + 2, 1.0);

    response = [header, tail];

    validateCRC(response);

    if byteCount ~= double(quantity) * 2
        error("Incorrect FC03 byte count.");
    end

    values = zeros(1, double(quantity), "uint16");

    for k = 1:double(quantity)
        dataIndex = 4 + (k - 1) * 2;

        values(k) = bitor( ...
            bitshift(uint16(response(dataIndex)), 8), ...
            uint16(response(dataIndex + 1)));
    end
end


function response = readExact(s, byteCount, timeoutSeconds)

    startTime = tic;

    while s.NumBytesAvailable < byteCount
        if toc(startTime) > timeoutSeconds
            error( ...
                "Serial timeout: expected %d bytes, received %d bytes.", ...
                byteCount, s.NumBytesAvailable);
        end

        pause(0.001);
    end

    response = read(s, byteCount, "uint8");
    response = reshape(uint8(response), 1, []);
end


function frame = appendCRC(data)

    crc = modbusCRC(data);

    frame = [
        uint8(data), ...
        uint8(bitand(crc, uint16(255))), ...
        uint8(bitshift(crc, -8))
    ];
end


function validateCRC(frame)

    receivedCRC = bitor( ...
        uint16(frame(end - 1)), ...
        bitshift(uint16(frame(end)), 8));

    calculatedCRC = modbusCRC(frame(1:end - 2));

    if receivedCRC ~= calculatedCRC
        error( ...
            "CRC error: received 0x%04X, calculated 0x%04X.", ...
            receivedCRC, calculatedCRC);
    end
end


function crc = modbusCRC(data)

    crc = uint16(hex2dec("FFFF"));
    polynomial = uint16(hex2dec("A001"));

    for k = 1:numel(data)
        crc = bitxor(crc, uint16(data(k)));

        for bitIndex = 1:8
            if bitand(crc, uint16(1))
                crc = bitxor(bitshift(crc, -1), polynomial);
            else
                crc = bitshift(crc, -1);
            end
        end
    end
end