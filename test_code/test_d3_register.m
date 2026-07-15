clc;
clear;

s = serialport("COM3", 921600, ...
    "DataBits", 8, ...
    "Parity", "none", ...
    "StopBits", 1, ...
    "Timeout", 1);

addresses = uint16([0 1 2 3]);
expected  = uint16([hex2dec("1234"), ...
                    hex2dec("5678"), ...
                    hex2dec("9ABC"), ...
                    hex2dec("DEF0")]);

for k = 1:numel(addresses)

    addr = addresses(k);

    data = uint8([
        1, 3, ...
        bitand(bitshift(addr, -8), 255), ...
        bitand(addr, 255), ...
        0, 1
    ]);

    crc = crc16(data);

    tx = uint8([
        data, ...
        bitand(crc, 255), ...
        bitand(bitshift(crc, -8), 255)
    ]);

    flush(s);
    write(s, tx, "uint8");

    raw = uint8([]);
    t0 = tic;

    while toc(t0) < 0.5
        n = s.NumBytesAvailable;

        if n > 0
            raw = [raw, read(s, n, "uint8")];
        end

        pause(0.005);
    end

    rx = raw;

    if numel(rx) >= numel(tx)
        if isequal(rx(1:numel(tx)), tx)
            rx = rx(numel(tx)+1:end);
        end
    end

    fprintf("\nAddress 0x%04X\n", addr);

    fprintf("TX:  ");
    printHex(tx);

    fprintf("RAW: ");
    printHex(raw);

    fprintf("RX:  ");
    printHex(rx);

    if numel(rx) ~= 7
        fprintf("FAIL: response length = %d\n", numel(rx));
        continue;
    end

    if crc16(rx) ~= 0
        fprintf("FAIL: CRC error\n");
        continue;
    end

    if rx(1) ~= 1 || rx(2) ~= 3 || rx(3) ~= 2
        fprintf("FAIL: invalid FC03 response\n");
        continue;
    end

    value = bitor( ...
        bitshift(uint16(rx(4)), 8), ...
        uint16(rx(5)));

    if value == expected(k)
        fprintf("PASS: value = 0x%04X\n", value);
    else
        fprintf("FAIL: value = 0x%04X, expected 0x%04X\n", ...
            value, expected(k));
    end
end

clear s;


function crc = crc16(data)

crc = uint16(hex2dec("FFFF"));

for b = uint8(data)

    crc = bitxor(crc, uint16(b));

    for i = 1:8
        if bitand(crc, 1)
            crc = bitxor( ...
                bitshift(crc, -1), ...
                uint16(hex2dec("A001")));
        else
            crc = bitshift(crc, -1);
        end
    end
end

end


function printHex(data)

if isempty(data)
    fprintf("<empty>\n");
    return;
end

for b = uint8(data)
    fprintf("%02X ", b);
end

fprintf("\n");

end