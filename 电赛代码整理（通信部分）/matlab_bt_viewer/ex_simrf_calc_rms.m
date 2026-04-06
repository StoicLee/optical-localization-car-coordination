function ex_simrf_calc_rms(block)
% Level-2 MATLAB file S-Function for calculating the Root-Mean-Square of the input in 512-sample window
% With real-time visualization of RMS values over simulation time
% output = rms(input)
%   Copyright 1990-2012 The MathWorks, Inc.
  setup(block);
  %endfunction

function setup(block)
  
  %% Register number of input and output ports
  block.NumInputPorts  = 1;
  block.NumOutputPorts = 1;

  %% Setup functional port properties to dynamically inherited.
  block.SetPreCompInpPortInfoToDynamic;
  block.SetPreCompOutPortInfoToDynamic;

  block.InputPort(1).Complexity   = 'Complex'; 
  block.InputPort(1).DataTypeId   = 0;
  block.InputPort(1).SamplingMode = 'Sample';
  block.InputPort(1).Dimensions   = 1;
  
  block.OutputPort(1).Complexity   = 'Real';
  block.OutputPort(1).DataTypeId   = 0;
  block.OutputPort(1).SamplingMode = 'Sample';
  block.OutputPort(1).Dimensions   = 1;

  block.InputPort(1).SampleTime  = [-1 0];
  block.OutputPort(1).SampleTime = [-1 0];
    
  %% Set the block simStateCompliance to default
  block.SimStateCompliance = 'DefaultSimState';

  %% Register methods
  block.RegBlockMethod('SetInputPortSampleTime',  @SetInpPortST);
  block.RegBlockMethod('SetOutputPortSampleTime', @SetOutPortST);
  block.RegBlockMethod('PostPropagationSetup',    @DoPostPropSetup);
  block.RegBlockMethod('ProcessParameters',       @ProcessPrms);
  block.RegBlockMethod('Start',                   @Start);  
  block.RegBlockMethod('Outputs',                 @Outputs);
    
%endfunction

% Set input port sample time
function SetInpPortST(block, idx, st)
  block.InputPort(1).SampleTime = st;
  block.OutputPort(1).SampleTime = [st(1)*512, st(2)];
%endfunction

function DoPostPropSetup(block)
  %% Setup Dwork  
  N = 512;                      %% Buffer length   
  block.NumDworks                = 1;
  block.Dwork(1).Name            = 'X';    
  block.Dwork(1).Dimensions      = N;
  block.Dwork(1).DatatypeID      = 0;
  block.Dwork(1).Complexity      = 'Complex';
  block.Dwork(1).UsedAsDiscState = true;
  
  %% Register all tunable parameters as runtime parameters.
  block.AutoRegRuntimePrms;

%endfunction

function ProcessPrms(block)
  block.AutoUpdateRuntimePrms;
 %endfunction

function Start(block)
    %% Initialize Dwork (buffer for input samples)
  block.Dwork(1).Data = zeros(1, 512);
  
  %% ==== 新增：初始化可视化图形窗口 ====
  h_fig = figure(...
      'Name','RMS Output Visualization',...
      'NumberTitle','off',...
      'Position',[100,100,800,400]); % 窗口位置和大小
  h_ax = axes(h_fig);
  xlabel(h_ax,'Simulation Time (s)');
  ylabel(h_ax,'RMS Value');
  title(h_ax,'Root-Mean-Square of Input (512-sample window)');
  grid(h_ax,'on');
  % 初始化空曲线（后续更新数据）
  h_line = plot(h_ax, [], [], 'b-', 'LineWidth',1.5);
  % 存储图形句柄和数据缓冲区到UserData，方便后续访问
  block.UserData = struct(...
      'h_fig',h_fig,...
      'h_ax',h_ax,...
      'h_line',h_line,...
      't',[],...          % 时间序列
      'rms_vals',[]);     % RMS值序列
endfunction

function Outputs(block)
  N  = 512;
  u = block.InputPort(1).Data;  % 当前输入样本
  X = block.Dwork(1).Data;      % 历史样本缓冲区
    
  %% 更新滑动窗口缓冲区
  X(2:N) = X(1:N-1);            % 窗口右移
  X(1)   = u;                   % 新样本加入窗口头部
  block.Dwork(1).Data = X;      % 保存更新后的缓冲区
  
  %% 仅在输出采样命中时计算RMS并更新图像
  if block.OutputPort(1).IsSampleHit
      rms_val = rms(X);          % 计算当前窗口RMS
      block.OutputPort(1).Data = rms_val;
      
      %% ==== 新增：实时更新可视化 ====
      ud = block.UserData;
      current_time = block.CurrentTime;  % 获取当前仿真时间
      
      % 追加新的时间和RMS数据
      ud.t = [ud.t, current_time];
      ud.rms_vals = [ud.rms_vals, rms_val];
      
      % 更新曲线数据
      set(ud.h_line, 'XData', ud.t, 'YData', ud.rms_vals);
      
      % 自动调整坐标轴范围（适配新数据）
      xlim(ud.h_ax, [min(ud.t), max(ud.t)]);
      ylim(ud.h_ax, [min(ud.rms_vals)-0.1*max(ud.rms_vals), max(ud.rms_vals)+0.1*max(ud.rms_vals)]);
      
      % 限制刷新频率，避免仿真卡顿
      drawnow limitrate;
      
      % 将更新后的数据存回block.UserData
      block.UserData = ud;
  end
endfunction