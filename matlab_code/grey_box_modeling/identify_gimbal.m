% FILE: Gimbal_Yaw_Identification.m
% DESCRIPTION: 电机云台 Yaw 轴非线性灰箱系统辨识主程序
% 辨识目标: 在给定转动惯量 J 的前提下，辨识粘滞摩擦 B、库仑摩擦 Tc 和控制增益 Ku
% 依赖文件: yaw_dynamics.m (确保位于当前工作路径，且文件名对应)
% 注意事项: 运行前需确保工作区已存在 u_clean 和 y_clean 数据，即文章第一部分我们初步处理后的数据

%% 1. 加载和预处理数据
disp('>>> 阶段 1/4: 加载与预处理数据...');

%映射输入输出数据
u_data = u_clean;   % 系统输入 u: 电机控制指令
y_data = y_clean;   % 系统输出 y: IMU测量的实际角速度

Ts = 0.001;         % 采样周期 (取决于Ozone采样频率和RTOS任务频率，此处为1ms)
N = length(y_data);

if N == 0
    error('ERROR: 数据源为空，请检查 u_clean 和 y_clean。');
end

% 注意单位统一 
% 物理方程中的运算基于国际标准单位制rad/s。
% 框架代码默认情况下陀螺仪数据的单位制应该是正确的，无需转换
% 若原始数据单位为 度/秒 (deg/s)，请取消以下注释进行转换，
% y_data = y_data * (pi / 180);

% 构建系统辨识专用数据对象 (iddata)
data = iddata(y_data, u_data, Ts);
data.InputName  = 'Control_Command';
data.InputUnit  = 'Unit'; 
data.OutputName = 'Yaw_Velocity';  
data.OutputUnit = 'rad/s';     
data.Tstart     = 0;
data.TimeUnit   = 's';

% 数据集分割: 70% 用于模型辨识(训练集)，30% 用于交叉验证(测试集)
split_idx = floor(0.7 * N);
data_est = data(1 : split_idx);
data_val = data(split_idx + 1 : end);

disp(['数据准备完毕. 总样本数: ', num2str(N)]);

%% 2. 定义非线性灰箱模型结构
disp('>>> 阶段 2/4: 构建 idnlgrey 模型...');

FileName = 'yaw_dynamics'; 
% Order = [输出个数 Ny, 输入个数 Nu, 状态个数 Nx]
Order    = [1, 1, 1];      
Ts_model = 0; % 0 表示建立连续时间微分方程模型

% 初始参数猜测 (依据物理经验粗略赋值，加快收敛)
% 顺序对应: [J; B; Tc; Ku]
InitialParamGuesses = [0.0250; 0.01; 0.15; 0.1];
InitialStateGuesses = 0;   % 假设云台初始静止 (速度为0)

% 实例化灰箱模型对象
nlmodel = idnlgrey(FileName, Order, InitialParamGuesses, InitialStateGuesses, Ts_model);
nlmodel.Name = 'Gimbal Yaw-Axis Velocity Model';

% 绑定参数名称与单位 (方便结果阅读)
nlmodel = setpar(nlmodel, 'Name', {'J_Inertia'; 'B_Viscous'; 'Tc_Coulomb'; 'Ku_Gain'});
nlmodel = setpar(nlmodel, 'Unit', {'kg*m^2'; 'N*m*s/rad'; 'N*m'; 'N*m/unit'});

% 绑定状态名称与单位
nlmodel = setinit(nlmodel, 'Name', {'Velocity_omega'});
nlmodel = setinit(nlmodel, 'Unit', {'rad/s'});

% 参数约束设置 (灰箱辨识的核心)
% 利用先验知识(如SolidWorks软件导出的质量属性)将转动惯量 J 固定(设为Fixed)。
% 这样做能极大降低非线性优化的搜索维度，防止求解器陷入局部最优或算出物理上荒谬的值。
nlmodel.Parameters(1).Value = 0.0250; % 请自行联系机械获取尽可能精确的云台绕Yaw轴转动时的转动惯量值，这对最终结果有巨大影响
nlmodel.Parameters(1).Fixed = true;   

% 释放其他待辨识参数，交给程序辨识
nlmodel.Parameters(2).Fixed = false; % B
nlmodel.Parameters(3).Fixed = false; % Tc
nlmodel.Parameters(4).Fixed = false; % Ku

% 允许求解器根据第一帧数据微调初始状态，消除初始截断误差
nlmodel.InitialStates(1).Fixed = false; 

%% 3. 执行参数寻优辨识
disp('>>> 阶段 3/4: 执行非线性最小二乘优化...');

% 配置优化求解器参数
opt = nlgreyestOptions;
opt.Display = 'on';           
opt.SearchMethod = 'auto'; % MATLAB会自动选择合适的算法

% 放宽最大迭代次数，保证复杂摩擦模型的充分收敛
opt.SearchOptions.MaxIter = 50; 
opt.SearchOptions.TolFun  = 1e-4; 
opt.SearchOptions.TolX    = 1e-4; 

tic;
% 核心辨识函数
estimated_model = nlgreyest(data_est, nlmodel, opt);
toc;

disp('优化求解完成!');

%% 4. 结果验证与可视化
disp('>>> 阶段 4/4: 生成验证报告...');

% 打印辨识出的最终物理参数
present(estimated_model);

% 1. 训练集拟合度分析 (自验证)
figure('Name', 'Estimation Fit', 'Color', 'w');
compare(data_est, estimated_model);
title('模型与训练数据的拟合度 (Estimation Data)');
grid on;

% 2. 测试集拟合度分析 (交叉验证)
% 若此处拟合度远低于图1，说明模型过拟合
figure('Name', 'Validation Fit', 'Color', 'w');
compare(data_val, estimated_model);
title('模型与测试数据的拟合度 (Validation Data)');
grid on;

% 3. 残差分析
% 理想情况: 自相关图在置信区间内(白噪声)，互相关图也无明显规律
% 若超出区间，说明还存在未建模的动态特性(如迟滞、高阶共振)
figure('Name', 'Residual Analysis', 'Color', 'w');
resid(data_val, estimated_model);
title('残差分析 (检查未建模动态)');