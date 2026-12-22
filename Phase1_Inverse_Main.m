clc
clear
close all



%% Inverse Kinematics

%   T_total = input('Please enter your Transformation matrix : (base)T(end) like [r11 r12 r13 px(m);r21 r22 r23 pY(m);p31 r32 r33 pz(m);0 0 0 1]')
T0b = [1 0 0 0;0 1 0 0;0 0 1 675/1000;0 0 0 1]; %Transformation matrix from base to zero
Tn6 = [1 0 0 0;0 1 0 0;0 0 1 158/1000;0 0 0 1]; %Transformation matrix from end-effector to 6
 T_total = [-0.707 0 -0.707 -181.109/1000;0 -1 0 0.0/1000;-0.707 0 +0.707 197.828/1000 ;0 0 0 1];
T_total = inv(T0b)*T_total*inv(Tn6);   %Transformation natrix from 6 to 0
d = [0 0 0 670 0 0]/1000;              %D-H parameters
a = [0  260 680 0 0 0]/1000;           %D-H parameters

px = T_total(1,4); py = T_total(2,4); pz = T_total(3,4);        
r11 = T_total(1,1); r12 = T_total(1,2); r13 = T_total(1,3);
r21 = T_total(2,1); r22 = T_total(2,2); r23 = T_total(2,3);
r31 = T_total(3,1); r32 = T_total(3,2); r33 = T_total(3,3);
d1 = d(1,1); d2 = d(1,2); d3 = d(1,3); d4 = d(1,4);
d5 = d(1,5); d6 = d(1,6); a1 = a(1,2); a2 = a(1,3);
a3 = a(1,4); a4 = a(1,5); a5 = a(1,6); a0 = a(1,1);

%theta = zeros(6,1,8);
%% Solver Based on Alternative approach
counter = -1;
    for i=1:2
        for j=1:2
            if i==1 && j ==1 
            theta1 = atan2(py,px)-atan2(d3,sqrt(px*px+py*py-d3*d3));
             K = (px*px+py*py+pz*pz+a1^2-(2*px*a1)/cos(theta1)-a2^2-a3^2-d4^2)/(2*a2);
              if(a3*a3+d4*d4-K*K<0)
                 continue
             end
            theta3 = atan2(a3,d4)-atan2(K,sqrt(a3*a3+d4*d4-K*K));
            disp("First & Second Solutions (rad) : ")
            end
            if i==1 && j==2 
            theta1 = atan2(py,px)-atan2(d3,sqrt(px*px+py*py-d3*d3));
             K = (px*px+py*py+pz*pz+a1^2-(2*px*a1)/cos(theta1)-a2^2-a3^2-d4^2)/(2*a2);
              if(a3*a3+d4*d4-K*K<0)
                 continue
             end
             
            theta3 = atan2(a3,d4)-atan2(K,-sqrt(a3*a3+d4*d4-K*K));
            disp("Third & Fourth Solutions (rad) : ")
            end
            if i==2 && j==1 
            theta1 = atan2(py,px)-atan2(d3,-sqrt(px*px+py*py-d3*d3));
             K = (px*px+py*py+pz*pz+a1^2-(2*px*a1)/cos(theta1)-a2^2-a3^2-d4^2)/(2*a2);
             if(a3*a3+d4*d4-K*K<0)
                 continue
             end
            theta3 = atan2(a3,d4)-atan2(K,sqrt(a3*a3+d4*d4-K*K));
            disp("Fifth & Sixth Solutions (rad) : ")
            end
            if i==2 && j==2 
            theta1 = atan2(py,px)-atan2(d3,-sqrt(px*px+py*py-d3*d3));
             K = (px*px+py*py+pz*pz+a1^2-(2*px*a1)/cos(theta1)-a2^2-a3^2-d4^2)/(2*a2);
             if(a3*a3+d4*d4-K*K<0)
                 continue
             end
            theta3 = atan2(a3,d4)-atan2(K,-sqrt(a3*a3+d4*d4-K*K));
            disp("Seventh & Eighth Solutions (rad) : ")
            end
            
            ff23 = (-a3-a2*cos(theta3))*pz-(cos(theta1)*px+sin(theta1)*py-a1)*(d4-a2*sin(theta3)); %first_element_of_atan2_of_theta23
            gg23 = (a2*sin(theta3)-d4)*pz+(a3+a2*cos(theta3))*(cos(theta1)*px+sin(theta1)*py-a1);  %second_element_of_atan2_of_theta23
            theta23 = atan2(ff23,gg23);
            theta2 = theta23-theta3;
             theta4 = atan2((-r13*sin(theta1)+r23*cos(theta1)),(-r13*cos(theta1)*cos(theta23)-r23*sin(theta1)*cos(theta23)+r33*sin(theta23)));
            s5 = -r13*(cos(theta1)*cos(theta23)*cos(theta4)+sin(theta1)*sin(theta4))-r23*(sin(theta1)*cos(theta23)*cos(theta4)-cos(theta1*sin(theta4)))+r33*(sin(theta23)*cos(theta4));
            c5 = r13*(-cos(theta1)*sin(theta23))+r23*(-sin(theta1)*sin(theta23))+r33*(-cos(theta23));
            theta5 = atan2(s5,c5);
             if theta5 <=0.001  && theta5 >=-0.001
                 theta4 = pi/3;
                 disp('The Transformation matrix is singular ')
             end

            
            s6 = -r11*(cos(theta1)*cos(theta23)*sin(theta4)-sin(theta1)*cos(theta4))-r21*(sin(theta1)*cos(theta23)*sin(theta4)+cos(theta1)*cos(theta4))+r31*(sin(theta23)*sin(theta4));
            c6 = r11*((cos(theta1)*cos(theta23)*cos(theta4)+sin(theta1)*sin(theta4))*cos(theta5)-cos(theta1)*sin(theta23)*sin(theta5))+r21*((sin(theta1)*cos(theta23)*cos(theta4)-cos(theta1)*sin(theta4))*cos(theta5)-sin(theta1)*sin(theta23)*sin(theta5))-r31*(sin(theta23)*cos(theta4)*cos(theta5)+cos(theta23)*sin(theta5));
            theta6 = atan2(s6,c6);
            
            counter = counter+2;
            theta(:,:,counter) = ([theta1 theta2 theta3 theta4 theta5 theta6]');            %Substituting calculated angles to theta total to save them 
            theta(:,:,counter+1) = ([theta1 theta2 theta3 theta4+pi -theta5 theta6+pi]');
            disp(theta(:,:,counter))
            disp(theta(:,:,counter+1))
            disp('Above Answers (deg) : ')
            disp(theta(:,:,counter)*180/pi)
            disp(theta(:,:,counter+1)*180/pi)
        end
    end
     YYY=size(theta);       
%% Check Answers

counterr = 0;
for i=1:YYY(3)
theta1 = theta(1,1,i)*180/pi;
theta2 = theta(2,1,i)*180/pi;
theta3 = theta(3,1,i)*180/pi;
theta4 = theta(4,1,i)*180/pi;
theta5 = theta(5,1,i)*180/pi;
theta6 = theta(6,1,i)*180/pi;
      if theta1<=185 && theta1>=-185 && (theta2<=35 && theta2>=-155) && theta3<=154 && theta3>=-130 && theta4<=350 && theta4>=-350 && theta5<=130 && theta5>=-130 && theta6<=350 && theta6>=-350  % LIMITATION OF JOINTS BASED ON CATALOG
         counterr = counterr +1;
      end
end

theta_cons = zeros(6,1,counterr);
counterr = 0;
for i=1:YYY(3)
theta1 = theta(1,1,i)*180/pi;
theta2 = theta(2,1,i)*180/pi;
theta3 = theta(3,1,i)*180/pi;
theta4 = theta(4,1,i)*180/pi;
theta5 = theta(5,1,i)*180/pi;
theta6 = theta(6,1,i)*180/pi;
      if theta1<=185 && theta1>=-185 && (theta2<=35 && theta2>=-155) && theta3<=154 && theta3>=-130 && theta4<=350 && theta4>=-350 && theta5<=130 && theta5>=-130 && theta6<=350 && theta6>=-350
         counterr = counterr +1;
         theta_cons(:,:,counterr) = theta(:,:,i);
         disp(' Reachable answer(s) : ')
         disp('Number : ')
         disp(counterr)
         disp(theta_cons(:,:,counterr))
      end
end


%% Forward Kinematics

for k=1:counterr
theta = [ 0 theta_cons(:,:,k)' 0];
 a=[0 0 260 680 0 0 0 0];%DH parameter
 d=[675 0 0 0 670 0 0 155];%DH parameter
 alpha=[0 0 -pi/2 0 -pi/2 pi/2 -pi/2 0];%DH parameter
W=eye(4);
for i=1:1:8
TT(:,:,i)=[cos(theta(i)),         -sin(theta(i)),      0     , a(i);
    sin(theta(i))*cos(alpha(i)),cos(alpha(i))*cos(theta(i)),-sin(alpha(i)),-sin(alpha(i))*d(i);
   sin(theta(i))*sin(alpha(i)),sin(alpha(i))*cos(theta(i)),cos(alpha(i)),cos(alpha(i))*d(i);
   0   , 0,   0,   1]; %make transformation for each frame

W=W*TT(:,:,i); %matrix product for finding 0T6
 X(i+1)=round(W(1,4)); %for draw robot
 Y(i+1)=round(W(2,4));%for draw robot
 Z(i+1)=round(W(3,4));%for draw robot
end
figure 
plot3(X,Y,Z,'o',X,Y,Z)
grid on
xlabel('X(mm)');
ylabel('Y(mm)');
zlabel('Z(mm)');
title('Schematic of configuration ')
disp('(b)T(end) : ')
disp('Number : ')
disp(k)
Tend = vpa(W,3)
end
disp('The input Transformation matrix : ')
disp(T0b*T_total*Tn6)