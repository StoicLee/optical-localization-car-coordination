% 该脚本的作用是初始化并同步两个LED设备。
clear all
% 生成udp端口对象
% 注意：WIFI连控制LED的WIFI，然后留意IP地址是否为192.168.0.100，如果不是要将主机的IP地址修改为该地址
LED_Controller = udpport("LocalHost","192.168.0.101","LocalPort",3333);

%初始化1号LED，靠近电脑的那个
LED1 = struct("IP_LED","192.168.0.106","Head_LED","S33S33S33S33S33","Period_LED",100,"DC_LED",5,"AC_LED",10,"Rec_Length",220);
Initialize_LED(LED_Controller,LED1)

%初始化2号LED，靠近打印机的那个
LED2 = struct("IP_LED","192.168.0.102","Head_LED","S55S55S55S55S55","Period_LED",100,"DC_LED",5,"AC_LED",10,"Rec_Length",220);
Initialize_LED(LED_Controller,LED2)

writeline(LED_Controller,"ATr",LED1.IP_LED,3333);%同步
writeline(LED_Controller,"ATr",LED2.IP_LED,3333);
writeline(LED_Controller,"ATt50",LED2.IP_LED,3333);

