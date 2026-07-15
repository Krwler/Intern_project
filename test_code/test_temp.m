clear;
clc;

port  = "COM3";
baud  = 921600;
slave = uint8(1);

oldPorts = serialportfind("Port", port);

if ~isempty(oldPorts)
    delete(oldPorts);
end

s = serialport( ...
    port, ...
    baud, ...
    "DataBits", 8, ...
    "Parity", "none", ...
    "StopBits", 1, ...
    "Timeout", 1);

flush(s);
pause(0.2);

registerNames = {
    "CTRL"
    "STATUS"
    "R_H"
    "R_L"
    "L_H"
    "L_L"
    "J_H"
    "J_L"
    "B_H"
    "B_L"
    "KT_H"
    "KT_L"
    "KE_H"
    "KE_L"
    "VA_H"
    "VA_L"
    "TL_H"
    "TL_L"
    "CURRENT_H"
    "CURRENT_L"
    "SPEED_H"
    "SPEED_L"
    "DT"
    "DIAG"
};

rwAddresses = uint16([ ...
    0, ...
    2:17, ...
    22 ...
]);

roAddresses = uint16([ ...
    1, ...
    18, 19, ...
    20, 21, ...
    23 ...
]);

passCount = 0;
failCount = 0;

fprintf("D3 Final Modbus RTU Test\n");
fprintf("Port: %s\n", port);
fprintf("Baud: %d, 8N1\n\n", baud);


%% Test 1: Read all 24 registers

fprintf("Test 1: FC03 read all 24 registers\n");

[ok, baseline, raw] = fc03Read( ...
    s, slave, uint16(0), uint16(24));

if ok
    for k = 1:24
        fprintf( ...
            "0x%04X %-10s = 0x%04X\n", ...
            k - 1, ...
            registerNames{k}, ...
            baseline(k));
    end
else
    printHex("RX raw", raw);
end

[passCount, failCount] = recordResult( ...
    passCount, failCount, ...
    "FC03 maximum 24-register read", ok);

if ~ok
    clear s;
    error("Cannot continue because the baseline read failed.");
end


%% Test 2: Test every writable register

fprintf("\nTest 2: FC06 writable-register verification\n");

for k = 1:numel(rwAddresses)

    addr = rwAddresses(k);
    originalValue = baseline(double(addr) + 1);

    testValue = bitxor( ...
        originalValue, ...
        uint16(hex2dec("5A5A")));

    if testValue == originalValue
        testValue = originalValue + uint16(1);
    end

    [writeAck, ~] = fc06Write( ...
        s, slave, addr, testValue);

    [readOk, readValue, ~] = fc03Read( ...
        s, slave, addr, uint16(1));

    writeVerified = ...
        writeAck && ...
        readOk && ...
        readValue(1) == testValue;

    [restoreAck, ~] = fc06Write( ...
        s, slave, addr, originalValue);

    [restoreReadOk, restoredValue, ~] = fc03Read( ...
        s, slave, addr, uint16(1));

    restoreVerified = ...
        restoreAck && ...
        restoreReadOk && ...
        restoredValue(1) == originalValue;

    testPassed = writeVerified && restoreVerified;

    label = sprintf( ...
        "RW address 0x%04X %-10s", ...
        addr, ...
        registerNames{double(addr) + 1});

    [passCount, failCount] = recordResult( ...
        passCount, failCount, label, testPassed);
end


%% Test 3: Test every read-only register

fprintf("\nTest 3: FC06 read-only-register rejection\n");

for k = 1:numel(roAddresses)

    addr = roAddresses(k);
    originalValue = baseline(double(addr) + 1);

    testValue = bitxor( ...
        originalValue, ...
        uint16(hex2dec("A55A")));

    request = buildRequest( ...
        slave, ...
        uint8(6), ...
        addr, ...
        testValue);

    exceptionOk = expectException( ...
        s, ...
        request, ...
        slave, ...
        uint8(hex2dec("86")), ...
        uint8(2));

    [readOk, readValue, ~] = fc03Read( ...
        s, slave, addr, uint16(1));

    unchanged = ...
        readOk && ...
        readValue(1) == originalValue;

    testPassed = exceptionOk && unchanged;

    label = sprintf( ...
        "RO address 0x%04X %-10s", ...
        addr, ...
        registerNames{double(addr) + 1});

    [passCount, failCount] = recordResult( ...
        passCount, failCount, label, testPassed);
end


%% Test 4: FC03 quantity zero

fprintf("\nTest 4: FC03 quantity = 0\n");

request = buildRequest( ...
    slave, ...
    uint8(3), ...
    uint16(0), ...
    uint16(0));

ok = expectException( ...
    s, ...
    request, ...
    slave, ...
    uint8(hex2dec("83")), ...
    uint8(2));

[passCount, failCount] = recordResult( ...
    passCount, failCount, ...
    "FC03 quantity zero rejected", ok);


%% Test 5: FC03 quantity greater than 24

fprintf("\nTest 5: FC03 quantity = 25\n");

request = buildRequest( ...
    slave, ...
    uint8(3), ...
    uint16(0), ...
    uint16(25));

ok = expectException( ...
    s, ...
    request, ...
    slave, ...
    uint8(hex2dec("83")), ...
    uint8(2));

[passCount, failCount] = recordResult( ...
    passCount, failCount, ...
    "FC03 quantity 25 rejected", ok);


%% Test 6: FC03 crossing final address

fprintf("\nTest 6: FC03 start 0x0017, quantity 2\n");

request = buildRequest( ...
    slave, ...
    uint8(3), ...
    uint16(hex2dec("0017")), ...
    uint16(2));

ok = expectException( ...
    s, ...
    request, ...
    slave, ...
    uint8(hex2dec("83")), ...
    uint8(2));

[passCount, failCount] = recordResult( ...
    passCount, failCount, ...
    "FC03 range crossing 0x0017 rejected", ok);


%% Test 7: FC06 outside register range

fprintf("\nTest 7: FC06 address 0x0018\n");

request = buildRequest( ...
    slave, ...
    uint8(6), ...
    uint16(hex2dec("0018")), ...
    uint16(hex2dec("1234")));

ok = expectException( ...
    s, ...
    request, ...
    slave, ...
    uint8(hex2dec("86")), ...
    uint8(2));

[passCount, failCount] = recordResult( ...
    passCount, failCount, ...
    "FC06 address 0x0018 rejected", ok);


%% Test 8: Unsupported function

fprintf("\nTest 8: Unsupported function code 0x04\n");

request = buildRequest( ...
    slave, ...
    uint8(4), ...
    uint16(0), ...
    uint16(1));

ok = expectException( ...
    s, ...
    request, ...
    slave, ...
    uint8(hex2dec("84")), ...
    uint8(1));

[passCount, failCount] = recordResult( ...
    passCount, failCount, ...
    "Unsupported function returns exception 0x01", ok);


%% Test 9: Invalid CRC

fprintf("\nTest 9: Invalid CRC\n");

request = buildRequest( ...
    slave, ...
    uint8(3), ...
    uint16(0), ...
    uint16(1));

request(end) = bitxor(request(end), uint8(1));

raw = exchangeFrame(s, request, 0.4);

ok = isempty(findAnyValidResponse(raw, slave));

if ~ok
    printHex("Unexpected RX", raw);
end

[passCount, failCount] = recordResult( ...
    passCount, failCount, ...
    "Invalid CRC produces no valid response", ok);


%% Test 10: Wrong slave address

fprintf("\nTest 10: Wrong slave address 0x02\n");

request = buildRequest( ...
    uint8(2), ...
    uint8(3), ...
    uint16(0), ...
    uint16(1));

raw = exchangeFrame(s, request, 0.4);

ok = isempty(findAnyValidResponse(raw, slave));

if ~ok
    printHex("Unexpected RX", raw);
end

[passCount, failCount] = recordResult( ...
    passCount, failCount, ...
    "Wrong slave address produces no response", ok);


%% Test 11: Final restoration check

fprintf("\nTest 11: Final register restoration check\n");

[ok, finalValues, raw] = fc03Read( ...
    s, slave, uint16(0), uint16(24));

restored = ok && isequal(finalValues, baseline);

if ~restored
    printHex("RX raw", raw);

    if ok
        for k = 1:24
            if finalValues(k) ~= baseline(k)
                fprintf( ...
                    "Mismatch 0x%04X: expected 0x%04X, got 0x%04X\n", ...
                    k - 1, ...
                    baseline(k), ...
                    finalValues(k));
            end
        end
    end
end

[passCount, failCount] = recordResult( ...
    passCount, failCount, ...
    "All registers restored to baseline", restored);


%% Summary

fprintf("\n========================================\n");
fprintf("Final test summary\n");
fprintf("PASS: %d\n", passCount);
fprintf("FAIL: %d\n", failCount);
fprintf("========================================\n");

if failCount == 0
    fprintf("D3 final verification: PASS\n");
else
    fprintf("D3 final verification: FAIL\n");
end

clear s;


function [ok, values, raw] = fc03Read( ...
    s, slave, address, quantity)

request = buildRequest( ...
    slave, ...
    uint8(3), ...
    address, ...
    quantity);

raw = exchangeFrame(s, request, 0.8);

frame = findFrame( ...
    raw, ...
    slave, ...
    uint8(3), ...
    quantity);

ok = ~isempty(frame);
values = uint16([]);

if ~ok
    return;
end

byteCount = double(frame(3));
registerCount = byteCount / 2;

values = zeros(1, registerCount, "uint16");

for k = 1:registerCount
    highByte = uint16(frame(2 * k + 2));
    lowByte  = uint16(frame(2 * k + 3));

    values(k) = bitor( ...
        bitshift(highByte, 8), ...
        lowByte);
end

end


function [ack, raw] = fc06Write( ...
    s, slave, address, value)

request = buildRequest( ...
    slave, ...
    uint8(6), ...
    address, ...
    value);

raw = exchangeFrame(s, request, 0.8);

frame = findFrame( ...
    raw, ...
    slave, ...
    uint8(6), ...
    uint16(0));

ack = ...
    ~isempty(frame) && ...
    isequal(frame, request);

end


function ok = expectException( ...
    s, request, slave, expectedFunction, expectedCode)

raw = exchangeFrame(s, request, 0.8);

frame = findFrame( ...
    raw, ...
    slave, ...
    expectedFunction, ...
    uint16(0));

ok = ...
    ~isempty(frame) && ...
    frame(3) == expectedCode;

if ~ok
    printHex("TX", request);
    printHex("RX raw", raw);
end

end


function request = buildRequest( ...
    slave, functionCode, address, value)

body = uint8([ ...
    slave, ...
    functionCode, ...
    bitand(bitshift(address, -8), uint16(255)), ...
    bitand(address, uint16(255)), ...
    bitand(bitshift(value, -8), uint16(255)), ...
    bitand(value, uint16(255)) ...
]);

crc = modbusCrc(body);

request = uint8([ ...
    body, ...
    bitand(crc, uint16(255)), ...
    bitshift(crc, -8) ...
]);

end


function raw = exchangeFrame(s, request, maximumWait)

flush(s);
pause(0.03);

write(s, request, "uint8");

raw = uint8([]);

totalTimer = tic;
quietTimer = tic;
receivedData = false;

while toc(totalTimer) < maximumWait

    available = s.NumBytesAvailable;

    if available > 0
        data = read(s, available, "uint8");

        raw = [raw, data(:).']; %#ok<AGROW>

        quietTimer = tic;
        receivedData = true;

    elseif receivedData && toc(quietTimer) >= 0.12
        break;
    end

    pause(0.003);
end

end


function frame = findFrame( ...
    raw, slave, expectedFunction, quantity)

frame = uint8([]);
raw = uint8(raw(:).');

for startIndex = 1:length(raw)

    if startIndex + 1 > length(raw)
        break;
    end

    if raw(startIndex) ~= slave
        continue;
    end

    if raw(startIndex + 1) ~= expectedFunction
        continue;
    end

    if expectedFunction == uint8(3)

        if startIndex + 2 > length(raw)
            continue;
        end

        expectedByteCount = double(quantity) * 2;

        if double(raw(startIndex + 2)) ~= expectedByteCount
            continue;
        end

        frameLength = 3 + expectedByteCount + 2;

    elseif expectedFunction == uint8(6)
        frameLength = 8;

    elseif bitand(expectedFunction, uint8(128)) ~= 0
        frameLength = 5;

    else
        continue;
    end

    endIndex = startIndex + frameLength - 1;

    if endIndex > length(raw)
        continue;
    end

    candidate = raw(startIndex:endIndex);

    if crcValid(candidate)
        frame = candidate;
        return;
    end
end

end


function frame = findAnyValidResponse(raw, slave)

frame = uint8([]);
raw = uint8(raw(:).');

for startIndex = 1:length(raw)

    if startIndex + 1 > length(raw)
        break;
    end

    if raw(startIndex) ~= slave
        continue;
    end

    functionCode = raw(startIndex + 1);

    if functionCode == uint8(3)

        if startIndex + 2 > length(raw)
            continue;
        end

        byteCount = double(raw(startIndex + 2));

        if mod(byteCount, 2) ~= 0
            continue;
        end

        frameLength = 3 + byteCount + 2;

    elseif functionCode == uint8(6)
        frameLength = 8;

    elseif bitand(functionCode, uint8(128)) ~= 0
        frameLength = 5;

    else
        continue;
    end

    endIndex = startIndex + frameLength - 1;

    if endIndex > length(raw)
        continue;
    end

    candidate = raw(startIndex:endIndex);

    if crcValid(candidate)
        frame = candidate;
        return;
    end
end

end


function ok = crcValid(frame)

if length(frame) < 4
    ok = false;
    return;
end

calculated = modbusCrc(frame(1:end - 2));

received = bitor( ...
    uint16(frame(end - 1)), ...
    bitshift(uint16(frame(end)), 8));

ok = calculated == received;

end


function crc = modbusCrc(data)

crc = uint16(hex2dec("FFFF"));

for k = 1:length(data)

    crc = bitxor(crc, uint16(data(k)));

    for bitIndex = 1:8
        if bitand(crc, uint16(1)) ~= 0
            crc = bitxor( ...
                bitshift(crc, -1), ...
                uint16(hex2dec("A001")));
        else
            crc = bitshift(crc, -1);
        end
    end
end

end


function [passCount, failCount] = recordResult( ...
    passCount, failCount, label, ok)

if ok
    fprintf("[PASS] %s\n", label);
    passCount = passCount + 1;
else
    fprintf("[FAIL] %s\n", label);
    failCount = failCount + 1;
end

end


function printHex(label, data)

fprintf("%s: ", label);

if isempty(data)
    fprintf("no data\n");
    return;
end

data = uint8(data(:).');

for k = 1:length(data)
    fprintf("%02X ", data(k));
end

fprintf("\n");

end