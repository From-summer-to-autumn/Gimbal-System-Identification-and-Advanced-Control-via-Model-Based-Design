%% 1. 准备数据
Ts = 0.001; % 采样时间
data = iddata(y_clean, u_clean, Ts); %以此构建辨识数据对象

%% 2. ETFE
% ETFE = Empirical Transfer Function Estimate
% 原理：直接做 FFT 相除，保留所有细节和噪声
G_etfe = etfe(data); 

%% 3. 画图对比
figure;
% 同时画出：ETFE实测曲线(蓝色)、TF1拟合模型(红色)
bode(G_etfe, 'b', tf1, 'r'); 

% 美化一下
legend('ETFE (原始FFT)', 'Identified Model (拟合模型)');
grid on;
title('拟合模型 与 原始FFT数据验证');