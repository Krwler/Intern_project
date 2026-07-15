clc;
clear;

% 串口参数
port = "COM3";
baud = 921600;

% 打开串口
s = serialport(port, baud);
s.Timeout = 1;

% 清空缓存
flush(s);

% 发送测试数据
tx_data = uint8('A');
write(s, tx_data, "uint8");

% 等待 FPGA 回传
pause(0.2);

% 读取返回数据
n = s.NumBytesAvailable;

if n > 0
    rx_data = read(s, n, "uint8");
    disp("Received:");
    disp(char(rx_data));
else
    disp("No data received.");
end

% 关闭串口
clear s;