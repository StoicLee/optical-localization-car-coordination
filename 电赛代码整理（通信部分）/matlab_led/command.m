% 该脚本的作用是控制LED发送移动指令
clear all
LED_Controller = udpport("LocalHost","192.168.0.100","LocalPort",3333);

% 在两个灯中的一个选为指令发送者
LED = struct("IP_LED","192.168.0.106","Head_LED","S33S33S33S33S33","Period_LED",100,"DC_LED",16,"AC_LED",5,"Rec_Length",220);

% input move commands
while(1)
    % 读入输入指令，任意指令除了s即可进行下一步，输入s回车即退出
    move = input("go on?",'s');
    if move == "s"
        break
    end
    % 输入指令0，1，2，3，4，5. 指令含义见excel（命令映射表）
    move_command(LED_Controller, LED.IP_LED, 3333)
end