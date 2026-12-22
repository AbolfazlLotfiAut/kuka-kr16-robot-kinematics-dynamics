clc
clear
close all



T_total = input('Please enter your Transformation matrix : (base)T(end) like [r11 r12 r13 px(m);r21 r22 r23 py(m);p31 r32 r33 pz(m);0 0 0 1]')
%T_total = [0.5 0.707 0.5 735.109/1000;0.5 -0.707 0.5 735.109/1000;0.707 0 -0.707 1245.498/1000 ;0 0 0 1];
% syms dd [1 6]
% syms thetaa [1 6]
% syms aa [1 6]
% syms alphaa [1 6]
dd = sym('dd',[1 6]);
thetaa = sym('thetaa',[1 6]);
aa = sym('aa',[1 6]);
alphaa = sym('alphaa',[1 6]);


for i=1:6
    T(:,:,i) = [cos(thetaa(i)) -sin(thetaa(i)) 0 aa(i);
        sin(thetaa(i))*cos(alphaa(i)) cos(thetaa(i))*cos(alphaa(i)) -sin(alphaa(i)) -sin(alphaa(i))*dd(i);
        sin(thetaa(i))*sin(alphaa(i)) cos(thetaa(i))*sin(alphaa(i)) cos(alphaa(i)) cos(alphaa(i))*dd(i);
        0 0 0 1 ];
end

T_total_sym = T(:,:,1);
for i=2:4
    T_total_sym = T_total_sym * T(:,:,i);    %Calulation of Transformation matrix from 4 to zero
end


 a=[ 0 260 680 0 0 0 ]/1000;%DH parameter
 d=[ 0 0 0 670 0 0 ]/1000;%DH parameter
 alpha=[ 0 -pi/2 0 -pi/2 pi/2 -pi/2 ];%DH parameter

e =a(1) ;f =a(2) ;g =a(3) ;h =a(4) ;
w =d(1) ;j =d(2) ;k =d(3) ;l =d(4) ;m =alpha(1) ;n =alpha(2) ;o =alpha(3) ;p =alpha(4) ;
T_total_sym = subs(T_total_sym,[aa(1) aa(2) aa(3) aa(4)],[e f g h]);
T_total_sym = subs(T_total_sym,[dd(1) dd(2) dd(3) dd(4)],[w j k l]);
T_total_sym = subs(T_total_sym,[alphaa(1) alphaa(2) alphaa(3) alphaa(4)],[m n o p]);




T0b = [1 0 0 0;0 1 0 0;0 0 1 675/1000;0 0 0 1];            %Transformation matrix from base to zero
Tn6 = [1 0 0 0;0 1 0 0;0 0 1 158/1000;0 0 0 1];            %Transformation matrix from end-effector to 6
% T_total = [0.196 0.751 -0.631 -18.588/1000;-0.957 0.287 0.044 53.772/1000;0.214 0.595 0.775 489.95/1000 ;0 0 0 1];
T_total = inv(T0b)*T_total*inv(Tn6);                       %Transformation natrix from 6 to 0


 px = T_total(1,4); py = T_total(2,4); pz = T_total(3,4);
r11 = T_total(1,1); r12 = T_total(1,2); r13 = T_total(1,3);
r21 = T_total(2,1); r22 = T_total(2,2); r23 = T_total(2,3);
r31 = T_total(3,1); r32 = T_total(3,2); r33 = T_total(3,3);
d1 = d(1,1); d2 = d(1,2); d3 = d(1,3); d4 = d(1,4);
d5 = d(1,5); d6 = d(1,6); a1 = a(1,2); a2 = a(1,3);
a3 = a(1,4); a4 = a(1,5); a5 = a(1,6); a0 = a(1,1);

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
            disp("First & Second Solutions : ")
            end
            if i==1 && j==2 
            theta1 = atan2(py,px)-atan2(d3,sqrt(px*px+py*py-d3*d3));
             K = (px*px+py*py+pz*pz+a1^2-(2*px*a1)/cos(theta1)-a2^2-a3^2-d4^2)/(2*a2);
                                       if(a3*a3+d4*d4-K*K<0)
                 continue
             end
            theta3 = atan2(a3,d4)-atan2(K,-sqrt(a3*a3+d4*d4-K*K));
            disp("Third & Fourth Solutions : ")
            end
            if i==2 && j==1 
            theta1 = atan2(py,px)-atan2(d3,-sqrt(px*px+py*py-d3*d3));
             K = (px*px+py*py+pz*pz+a1^2-(2*px*a1)/cos(theta1)-a2^2-a3^2-d4^2)/(2*a2);
                                       if(a3*a3+d4*d4-K*K<0)
                 continue
             end
            theta3 = atan2(a3,d4)-atan2(K,sqrt(a3*a3+d4*d4-K*K));
            disp("Fifth & Sixth Solutions : ")
            end
            if i==2 && j==2 
            theta1 = atan2(py,px)-atan2(d3,-sqrt(px*px+py*py-d3*d3));
             K = (px*px+py*py+pz*pz+a1^2-(2*px*a1)/cos(theta1)-a2^2-a3^2-d4^2)/(2*a2);
                                       if(a3*a3+d4*d4-K*K<0)
                 continue
             end
            theta3 = atan2(a3,d4)-atan2(K,-sqrt(a3*a3+d4*d4-K*K));
            disp("Seventh & Eighth Solutions : ")
            end
            
            ff23 = (-a3-a2*cos(theta3))*pz-(cos(theta1)*px+sin(theta1)*py-a1)*(d4-a2*sin(theta3)); %first_element_of_atan2_of_theta23
            gg23 = (a2*sin(theta3)-d4)*pz+(a3+a2*cos(theta3))*(cos(theta1)*px+sin(theta1)*py-a1);  %second_element_of_atan2_of_theta23
            theta23 = atan2(ff23,gg23);
            theta2 = theta23-theta3;



            q = theta1;b =theta2 ;c =theta3 ;s =0 ;
            T_total_sym_1 = subs(T_total_sym,[thetaa(1) thetaa(2) thetaa(3) thetaa(4)],[q b c s]);
            T_total_sym_double = double(T_total_sym_1);
            R_euler_1 = T_total_sym_double(1:3,1:3);

            R_euler = inv(R_euler_1)*T_total(1:3,1:3);
            beta_euler = -atan2(sqrt(R_euler(3,1)^2+R_euler(3,2)^2),R_euler(3,3));
            alpha_euler = atan2(R_euler(2,3)/sin(beta_euler),R_euler(1,3)/sin(beta_euler));
            gamma_euler = atan2(R_euler(3,2)/sin(beta_euler),-R_euler(3,1)/sin(beta_euler));
            theta4 = alpha_euler;
            theta5 = beta_euler;
                         if theta5 <=0.001  && theta5 >=-0.001
                 theta4 = pi/3;
                 disp('The Transformation matrix is singular ')
             end
            theta6 = gamma_euler;
            quater_1 = [theta4 -theta5 theta6];
            quater_2 = [theta4+pi theta5 theta6+pi]; 
            disp('Quaternion parameters for last three angles : ')
             quaternion_parameters = eul2quat(quater_1);
             quaternion_parameters = eul2quat(quater_2);
             eul2quat(quater_1)
             eul2quat(quater_2)
             disp('Euler angles : ')
             [alpha_euler -beta_euler gamma_euler]
             [alpha_euler+pi beta_euler gamma_euler+pi]
             counter = counter+2;
            disp('Solutions based on Euler and quaternions : ')
            round([theta1 theta2 theta3 theta4 -theta5 theta6]*180/pi)
            round([theta1 theta2 theta3 theta4+pi theta5 theta6+pi]*180/pi)
            theta(:,:,counter) = ([theta1 theta2 theta3 theta4 -theta5 theta6]');
            theta(:,:,counter+1) = ([theta1 theta2 theta3 theta4+pi theta5 theta6+pi]');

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
      if theta1<=185 && theta1>=-185 && (theta2<=35 && theta2>=-155) && theta3<=154 && theta3>=-130 && theta4<=350 && theta4>=-350 && theta5<=130 && theta5>=-130 && theta6<=350 && theta6>=-350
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
         disp(theta_cons(:,:,counterr)*180/pi)
         disp('Euler Angles : ')
         disp(theta(4:6,:,i)*180/pi)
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
plot3(X,Y,Z,'o',X,Y,Z,'Linewidth',4)
grid on
xlabel('X(mm)');
ylabel('Y(mm)');
zlabel('Z(mm)');
title('Schematic of configuration ')

% for i=1:4
%     for j=1:4
%       W(i,j) = round(W(i,j),3);
%     end
% end
disp('(b)T(end) for Reachable solution Number  : ')
disp(k)
Tend = vpa(W,3)
end
disp('The input Transformation matrix : ')
disp(T0b*T_total*Tn6)