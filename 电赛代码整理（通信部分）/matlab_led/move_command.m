function move_command(LED_Controller, IP_LED, interface)
%move_command 此处提供此函数的摘要
%   此处提供详细说明
%   this funcion is for LED controler.
%   input 1,2,0,3,4,5 in terminal and LED will output ascll of S11*5 ...
%   input parameter:
%       LED_Controller = class created by udpport
%       IP_LED: IP OF LED
%       INTERFACE: such as 3333, which is default
    delay = 0;
    command = input("please input command",'s');
    if(command == "1")
        writeline(LED_Controller,"AT1",IP_LED,interface);%同步
        ACK_LED(LED_Controller,delay);
%         writeline(LED_Controller,"ATr",LED1.IP_LED,3333);%同步
%         writeline(LED_Controller,"ATr",LED1.IP_LED,3333);%同步
    elseif(command == "2")
        writeline(LED_Controller,"AT2",IP_LED,interface);%同步
        ACK_LED(LED_Controller,delay);
%         writeline(LED_Controller,"ATr",LED1.IP_LED,3333);%同步
%         writeline(LED_Controller,"ATr",LED1.IP_LED,3333);%同步
    elseif(command == "0")
        writeline(LED_Controller,"AT0",IP_LED,interface);%同步
        ACK_LED(LED_Controller,delay);
%         writeline(LED_Controller,"ATr",LED1.IP_LED,3333);%同步
%         writeline(LED_Controller,"ATr",LED1.IP_LED,3333);%同步
    elseif(command == "3")
        writeline(LED_Controller,"AT3",IP_LED,interface);%同步
        ACK_LED(LED_Controller,delay);
%         writeline(LED_Controller,"ATr",LED1.IP_LED,3333);%同步
%         writeline(LED_Controller,"ATr",LED1.IP_LED,3333);%同步
    elseif(command == "4")
        writeline(LED_Controller,"AT4",IP_LED,interface);%同步
        ACK_LED(LED_Controller,delay);
%         writeline(LED_Controller,"ATr",LED1.IP_LED,3333);%同步
%         writeline(LED_Controller,"ATr",LED1.IP_LED,3333);%同步
    elseif(command == "5")
        writeline(LED_Controller,"AT5",IP_LED,interface);%同步5
        ACK_LED(LED_Controller,delay);
%         writeline(LED_Controller,"ATr",LED1.IP_LED,3333);%同步
%         writeline(LED_Controller,"ATr",LED1.IP_LED,3333);%同步
    end
    


end