% clc
clear
% close all
%%
theta =  sym ('theta', [1 9],'real')
theta1=0
theta8=0
theta(1)=0
theta(2)=0
theta(9)=0
 a=[0 0 0 260 680 0 0 0 0];%DH parameter
 d=[0 675 0 0 0 670 0 0 158];%DH parameter
 alpha=[0 0 0 -pi/2 0 -pi/2 pi/2 -pi/2 0];%DH parameter
W=eye(4);
for i=1:1:9
TT(:,:,i)=vpa([cos(theta(i)),         -sin(theta(i)),      0     , a(i);
    sin(theta(i))*cos(alpha(i)),cos(alpha(i))*cos(theta(i)),-sin(alpha(i)),-sin(alpha(i))*d(i);
   sin(theta(i))*sin(alpha(i)),sin(alpha(i))*cos(theta(i)),cos(alpha(i)),cos(alpha(i))*d(i);
   0   , 0,   0,   1],2); %make transformation for each frame

W=W*TT(:,:,i); %matrix product for finding bTend
  X(i+1)=round(W(1,4)); %for draw robot
  Y(i+1)=round(W(2,4)); %for draw robot
  Z(i+1)=round(W(3,4)); %for draw robot
 O(:,i)=W(1:3,4);
 z(:,i)=W(1:3,3);
end
%%
 m = [70.9 0  20.1 13.5 14.5 0 0 1.7 0]';
I = zeros(3,3,9);
I(:,:,1) = [1.748 0.035 -0.061; 0.035 2.178 0; -0.061 0 2.234];
I(:,:,3) = [0.43 -0.009 0.23; -0.009 0.72 -0.004; 0.23 -0.004 0.54];
I(:,:,4) = [0.056 0.001 -0.025; 0.001 0.55 0; -0.025 0 0.55];
I(:,:,5) = [0.91 0.04 -0.001;0.04 0.062 0.03; -0.001 0.03 0.92];
I(:,:,8) = [0.012 0 0;0 0.006 0.003;0 0.003 0.008];

p_c = zeros(3,1,9);
p_c(:,:,1) = [0.0017 0.0434 0.1586]';
p_c(:,:,3) = [0.147 0 0.12]';
p_c(:,:,4) = [0.31 0 -0.054]';
p_c(:,:,5) = [0.01 0.18 -0.02]';
p_c(:,:,8) = [0 0 0.05]';

p = zeros(3,1,10);
p(:,:,2) = [0 0 0.675]';
% p(:,:,3) = 2*[0.147 0 0.12]';
p(:,:,4) = [0.26 0 0]';
p(:,:,5) = [0.68 0 0]';
p(:,:,6) = [0 0.67 0]';
% p(:,:,8) = 2*[0 0 0]';
p(:,:,9) = [0 0 0.158]';





%%
% m = sym ('m', [8 1]);
% m(1) = 0;
% m(2) = 0;
theta_dot = sym ('theta_dot', [9 1],'real');
theta_dot(1) = 0;
theta_dot(2) = 0;
% theta_dot(3) = 0;
theta_dot(9) = 0;
theta_double_dot = sym ('theta_double_dot', [9 1],'real');
theta_double_dot(1) = 0;
theta_double_dot(2) = 0;
% theta_double_dot(3) = 0;
theta_double_dot(9) = 0;
% p_c =  sym ('p_c', [3 1 8]);
% p_c(:,:,1) = 0;
% p_c(:,:,2) = 0;
% p =  sym ('p', [3 1 8]);         % Each Link length in X dirextion 
% p(:,:,1) = 0;
% p(:,:,2) = 0;
% for y=1:8
%     
%     p_c(2,1,y) = 0;
%     p_c(3,1,y) = 0;
%     p(2,1,y) = 0;
%     p(3,1,y) = 0;
%     
% end
omega = sym ('omega', [3 1 9],'real');     % 1-->Base && 8-->frame 6 && 9-->end_effector
omega_dot = sym ('omega_dot', [3 1 9],'real'); 
omega(:,:,1)=0;
omega(:,:,2)=0;
omega(:,:,9)=0;
omega_dot(:,:,1)=0;
omega_dot(:,:,2)=0;
omega_dot(:,:,9)=0;
v_dot = sym ('v_dot', [3 1 9],'real');
% v_dot(:,:,1) = 0;
% v_dot(:,:,2) = 0;
g = sym ('g','real');

v_dot(:,1,1) = [0 0 g]';
v_c_dot = sym ('v_c_dot', [3 1 9],'real');
F = sym ('F', [3 1 9],'real');
N = sym ('N', [3 1 9],'real');
N(:,:,1) = 0;
N(:,:,2) = 0;
F(:,:,1) = 0;
F(:,:,2) = 0;
f = sym ('f', [3 1 10],'real');
n = sym ('n', [3 1 10],'real');
% f(:,:,10) = 0;
% n(:,:,10) = 0;
tau = sym ('tau', [9 1],'real');
% I = sym ('I', [3 3 8]);
R = sym ('R', [3 3 9],'real'); 

for k=2:9
    R(:,:,k-1)=TT(1:3,1:3,k);
end
R(:,:,9)=eye(3);
% TT(1:3,1:3,k)

for i=1:8

    omega(:,:,i+1) = R(:,:,i)'*omega(:,:,i)+theta_dot(i+1)*[0 0 1]';
                 for o=1:3
                 [coef , eq] = coeffs(omega(o,:,i+1));
                   roundcoef = round(coef,3);
                 omega(o,:,i+1) = dot(roundcoef,eq);

                 end
    omega_dot(:,:,i+1) = R(:,:,i)'*omega_dot(:,:,i)+cross((R(:,:,i)'*omega(:,:,i)),(theta_dot(i+1)*[0 0 1]'))+theta_double_dot(i+1)*[0 0 1]';
                 for o=1:3
                 [coef , eq] = coeffs(omega_dot(o,:,i+1));
                    roundcoef = round(coef,3);
                 omega_dot(o,:,i+1) = dot(roundcoef,eq);
                 end   
    v_dot(:,:,i+1) = R(:,:,i)'*(cross(omega_dot(:,:,i),p(:,:,i+1))+cross(omega(:,:,i),(cross(omega(:,:,i),p(:,:,i+1))))+v_dot(:,:,i));
                 for o=1:3
                 [coef , eq] = coeffs(v_dot(o,:,i+1));
                    roundcoef = round(coef,3);
                 v_dot(o,:,i+1) = dot(roundcoef,eq);
                 end    
    v_c_dot(:,:,i+1) = cross(omega_dot(:,:,i+1),p_c(:,:,i+1))+cross(omega(:,:,i+1),(cross(omega(:,:,i+1),p_c(:,:,i+1))))+v_dot(:,:,i+1);
                 for o=1:3
                 [coef , eq] = coeffs(v_c_dot(o,:,i+1));
                    roundcoef = round(coef,3);
                 v_c_dot(o,:,i+1) = dot(roundcoef,eq);
                 end    
    F(:,:,i+1) = m(i+1)*v_c_dot(:,:,i+1);
                 for o=1:3
                 [coef , eq] = coeffs(F(o,:,i+1));
                    roundcoef = round(coef,3);
                 F(o,:,i+1) = dot(roundcoef,eq);
                 end    
    N(:,:,i+1) = I(:,:,i+1)*omega_dot(:,:,i+1)+cross(omega(:,:,i+1),(I(:,:,i+1)*omega(:,:,i+1)));
                 for o=1:3
                 [coef , eq] = coeffs(N(o,:,i+1));
                    roundcoef = round(coef,3);
                 N(o,:,i+1) = dot(roundcoef,eq);
                 end
end

    


counter = 9;
for j=1:8
    
    
    f(:,:,counter) = (R(:,:,counter))*f(:,:,counter+1)+F(:,:,counter);
                 for o=1:3
                 [coef , eq] = coeffs(f(o,:,counter));
                 roundcoef = round(coef,3);
                 f(o,:,counter) = dot(roundcoef,eq);
                 end
    n(:,:,counter) = N(:,:,counter)+(R(:,:,counter))*n(:,:,counter+1)+cross(p_c(:,:,counter),F(:,:,counter))+cross(p(:,:,counter+1),((R(:,:,counter))*f(:,:,counter+1)));
                 for o=1:3
                 [coef , eq] = coeffs(n(o,:,counter));
                 roundcoef = round(coef,3);
                 n(o,:,counter) = dot(roundcoef,eq);
                 end
    tau(counter) = n(3,1,counter)';
                 [coef , eq] = coeffs(tau(counter));
                 roundcoef = round(coef,3);
                 tau(counter) = dot(roundcoef,eq);

    counter = counter-1;
    
end
% theta3=0
% theta4 =0
% theta5=0
% theta6=0
% theta7 =0
% theta8 =0;
% theta_dot3=0
% theta_dot4=0
% theta_dot5=0
% theta_dot6=0
% theta_dot7=0
% theta_dot8=0
% theta_double_dot3=0
% theta_double_dot4=0
% theta_double_dot5=0
% theta_double_dot6=0
% theta_double_dot7=0
% theta_double_dot8=0
% M = zeros(6,6);
% for i=1:6
% 
%    [kk,jj] = coeffs(tau(i+1),[theta_double_dot(1) theta_double_dot(2) theta_double_dot(3) theta_double_dot(4) theta_double_dot(5) theta_double_dot(6) theta_double_dot(7) theta_double_dot(8) theta_double_dot(9)])
%      subs(N(:,:,9),[theta],[0 0 0 0 0 0 0 0])
%  for i=2:8
% [kk,jj] = coeffs(tau(i),[ theta_double_dot(3) theta_double_dot(4) theta_double_dot(5) theta_double_dot(6) theta_double_dot(7) theta_double_dot(8)])
% for o=1:6
% ll(i,o)=kk(o)
% end
% end
% end
%% M 
 for i=3:8
 [kk,jj] = coeffs(tau(i),[ theta_double_dot(3) theta_double_dot(4) theta_double_dot(5) theta_double_dot(6) theta_double_dot(7) theta_double_dot(8)]);
 for o=1:6
 M(i-2,o)=kk(o);
 end
 end


 %% G
 for i=3:7
 [aa,bb] = coeffs(tau(i),g);
 G(i-2)=aa(1);
 end
 G(6) = 0;
G=g*G;
 %% V

for i=3:7
 [kk,jj] = coeffs(tau(i),[ theta_double_dot(3) theta_double_dot(4) theta_double_dot(5) theta_double_dot(6) theta_double_dot(7) theta_double_dot(8) g]);
 V(i-2)=kk(8);
 
end
[kk,jj] = coeffs(tau(8),[ theta_double_dot(3) theta_double_dot(4) theta_double_dot(5) theta_double_dot(6) theta_double_dot(7) theta_double_dot(8) ]);
 V(6)=kk(7);
  syms t_1 t_2 t_3 t_4 t_5 t_6 t_1_dot t_2_dot t_3_dot t_4_dot t_5_dot t_6_dot t_1_double_dot t_2_double_dot t_3_double_dot t_4_double_dot t_5_double_dot t_6_double_dot
 M = subs(M,[theta(3) theta(4) theta(5) theta(6) theta(7) theta(8) theta_dot(3) theta_dot(4) theta_dot(5) theta_dot(6) theta_dot(7) theta_dot(8) theta_double_dot(3) theta_double_dot(4) theta_double_dot(5) theta_double_dot(6) theta_double_dot(7) theta_double_dot(8)] ,[t_1 t_2 t_3 t_4 t_5 t_6 t_1_dot t_2_dot t_3_dot t_4_dot t_5_dot t_6_dot t_1_double_dot t_2_double_dot t_3_double_dot t_4_double_dot t_5_double_dot t_6_double_dot])
 G = subs(G,[theta(3) theta(4) theta(5) theta(6) theta(7) theta(8) theta_dot(3) theta_dot(4) theta_dot(5) theta_dot(6) theta_dot(7) theta_dot(8) theta_double_dot(3) theta_double_dot(4) theta_double_dot(5) theta_double_dot(6) theta_double_dot(7) theta_double_dot(8)] ,[t_1 t_2 t_3 t_4 t_5 t_6 t_1_dot t_2_dot t_3_dot t_4_dot t_5_dot t_6_dot t_1_double_dot t_2_double_dot t_3_double_dot t_4_double_dot t_5_double_dot t_6_double_dot])
 V = subs(V,[theta(3) theta(4) theta(5) theta(6) theta(7) theta(8) theta_dot(3) theta_dot(4) theta_dot(5) theta_dot(6) theta_dot(7) theta_dot(8) theta_double_dot(3) theta_double_dot(4) theta_double_dot(5) theta_double_dot(6) theta_double_dot(7) theta_double_dot(8)] ,[t_1 t_2 t_3 t_4 t_5 t_6 t_1_dot t_2_dot t_3_dot t_4_dot t_5_dot t_6_dot t_1_double_dot t_2_double_dot t_3_double_dot t_4_double_dot t_5_double_dot t_6_double_dot])

matlabFunctionBlock('ali/M',M)
   matlabFunctionBlock('ali/V',V)
   matlabFunctionBlock('ali/G',G)


