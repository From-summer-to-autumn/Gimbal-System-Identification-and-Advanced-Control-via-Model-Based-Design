%% 1. 导入与预处理
input_signal = sys_id_target_speed;  % 系统输入电流
output_signal = gimba_IMU_dataGyro2; % 实际测量速度

%% 2. 寻找有效数据段
% 寻找输入信号第一个不为 0 的点作为起点
start_idx = find(input_signal ~= 0, 1, 'first');

% 寻找输入信号最后一个不为 0 的点作为终点
%end_idx = find(input_signal ~= 0, 1, 'last');

% 如果数据有噪声导致找不到绝对的0，可以使用阈值，例如：
 threshold = 0.1;
% start_idx = find(abs(input_signal) > threshold, 1, 'first');
% 此处我选择使用阈值的原因是再往后高频下噪声的影响实在过大，如果噪声影响不大不必这样做
 end_idx = find(abs(output_signal) > threshold, 1, 'last');

%% 3. 截取有效数据
% 只保留从 start_idx 到 end_idx 之间的数据
u_clean = input_signal(start_idx:end_idx); % 输入 (Input)
y_clean = output_signal(start_idx:end_idx); % 输出 (Output)

%% 4. 重构时间轴 
% 我们不需要原始的时间戳列，而是需要固定的采样时间
% 步兵的控制周期是 1ms 
Ts = 0.001; 
N = length(u_clean); % 数据长度

% 生成新的时间向量，从 0 开始
t_clean = (0:N-1)' * Ts;

%% 5. 验证波形
figure;
subplot(2,1,1);
plot(t_clean, u_clean);
title('清洗后的输入信号');
grid on;

subplot(2,1,2);
plot(t_clean, y_clean);
title('清洗后的输出信号');
xlabel('Time (s)');
grid on;