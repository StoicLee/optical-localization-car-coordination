function ACK_LED(LED_Controller,Delay_Time)
% LED_Controller: UDP通信对象（由udpport创建）
% Delay_Time: 初始延迟时间（秒）
% data: 返回接收到的数据，超时返回空数组
% 功能：等待LED控制器的ACK回复，超时1秒后自动退出

    % 初始延迟（可选）
    pause(Delay_Time);
    
    % 初始化
    data = [];
    startTime = tic;  % 开始计时
    timeout = 1;      % 超时时间（秒）
    
    % 主循环
    while toc(startTime) < timeout
        % 检查是否有可用数据
        if LED_Controller.NumBytesAvailable > 0
            % 一次性读取所有可用数据（更高效）
            newData = read(LED_Controller, LED_Controller.NumBytesAvailable, "uint8");
            data = [data, newData];
            
            % 显示接收到的数据
            if ~isempty(data)
                charData = char(data);
                disp(['Received: ', charData]);
                flush(LED_Controller, 'input');  % 清空输入缓冲区
                break;  % 收到数据，退出循环
            end
        end
        
        % 短暂暂停以降低CPU占用
        pause(0.01);
    end
    
    % 超时处理
    if isempty(data)
        disp('Timeout: No response received within 1 second.');
    end
    
    % 转换为字符（如果不需要二进制数据）
    if ~isempty(data)
        data = char(data);
    end