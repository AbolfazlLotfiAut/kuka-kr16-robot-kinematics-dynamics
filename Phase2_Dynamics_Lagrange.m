clc
% clear;
close all;
%%
M=zeros(8);
% theta=zeros(1,8);
% 
%  %in below loop get Joint patameter from user
%  for i=1:1:6
% 
%      theta(i+1)=round(input('Enter teta i'),4);
%  
%  end
% syms theta [1 8]

 theta =  sym ('theta', [1 8],'real');

 a=[0 0 260 680 0 0 0 0];%DH parameter
 d=[675 0 0 0 670 0 0 158];%DH parameter
 alpha=[0 0 -pi/2 0 -pi/2 pi/2 -pi/2 0];%DH parameter
W=eye(4);



nn=0;
for i=1:1:8
TT(:,:,i)=vpa([cos(theta(i)),         -sin(theta(i)),      0     , a(i);
    sin(theta(i))*cos(alpha(i)),cos(alpha(i))*cos(theta(i)),-sin(alpha(i)),-sin(alpha(i))*d(i);
   sin(theta(i))*sin(alpha(i)),sin(alpha(i))*cos(theta(i)),cos(alpha(i)),cos(alpha(i))*d(i);
   0   , 0,   0,   1],2); %make transformation for each frame
R(:,:,i)=TT(1:3,1:3,i);

W=(W*TT(:,:,i)); %matrix product for finding bTend
for ii=1:1:16
    [C,T]=coeffs(W(ii));
    C=round(C,4);

    W(ii)=(dot(C,T));
end
for k=1:8
 Jv(1,k,i)=((diff(W(1,4),theta(k)))/1000);
 Jv(2,k,i)=((diff(W(2,4),theta(k)))/1000);
 Jv(3,k,i)=((diff(W(3,4),theta(k)))/1000);
end

 JJw(:,i,i)=(W(1:3,3));
T0(:,:,i)=(W)
end
nn=0
Jw(:,:,1)=JJw(:,1,1)
Jw(:,:,2)=JJw(:,2,2)+Jw(:,:,1)
Jw(:,:,3)=JJw(:,3,3)+Jw(:,:,2)
Jw(:,:,4)=JJw(:,4,4)+Jw(:,:,3)
Jw(:,:,5)=JJw(:,5,5)+Jw(:,:,4)
Jw(:,:,6)=JJw(:,6,6)+Jw(:,:,5)
Jw(:,:,7)=JJw(:,7,7)+Jw(:,:,6)
Jw(:,:,8)=JJw(:,8,8)+Jw(:,:,7)

m=[70.9,0,20.1,13.5,14.5,0,0,1.7];
I = zeros(3,3,8);
I(:,:,1) = [1.748 0.035 -0.061; 0.035 2.178 0; -0.061 0 2.234];
I(:,:,3) = [0.43 -0.009 0.23; -0.009 0.72 -0.004; 0.23 -0.004 0.54];
I(:,:,4) = [0.056 0.001 -0.025; 0.001 0.55 0; -0.025 0 0.55];
I(:,:,5) = [0.91 0.04 -0.001;0.04 0.062 0.03; -0.001 0.03 0.92];
I(:,:,8) = [0.012 0 0;0 0.006 0.003;0 0.003 0.008];
% M =  sym ('M', [8 8],'real');
for i=1:8
    if i==1
        M= (m(i)*Jv(:,:,i)'*Jv(:,:,i)+Jw(:,:,i)'*R(:,:,i)*I(:,:,i)*R(:,:,i)'*Jw(:,:,i))
    else
A=( m(i)*Jv(:,:,i)'*Jv(:,:,i)+Jw(:,:,i)'*R(:,:,i)*I(:,:,i)*R(:,:,i)'*Jw(:,:,i))
if(i==5)        
for ii=1:1:64
    [C,T]=coeffs(A(ii));
    C=round(C,3);

    A(ii)=(dot(C,T));
end
end
   M=M+A;
    end
end
%%
P=0;
r(:,1)=[0.0017;0.0434;0.1586;1]
r(:,2)=[0;0;0;1]
r(:,3)=[0.147;0.0;0.120;1]
r(:,4)=[0.31;0;-0.054;1]
r(:,5)=[0.01;0.18;-0.02;1]
r(:,6)=[0;0;0;1]
r(:,7)=[0;0;0;1]
r(:,8)=[0;0;0.05;1]
syms g
assumeAlso(g ,'real')

for i=1:8
    r0=T0(:,:,i)*r(:,i)
P=P+m(i)*g*r0(3);
end
syms t real
syms q1(t) 
syms q2(t) 
syms q3(t) 
syms q4(t) 
syms q5(t) 
syms q6(t) 
syms q7(t)  
syms q8(t)
assumeAlso(q1(t) ,'real')
assumeAlso(q2(t) ,'real')
assumeAlso(q3(t) ,'real')
assumeAlso(q4(t) ,'real')
assumeAlso(q5(t) ,'real')
assumeAlso(q6(t) ,'real')
assumeAlso(q7(t) ,'real')
assumeAlso(q8(t) ,'real')

% theta_dot =  sym ('theta_dot(t)', [1 8],'real');
% theta_2dot =  sym ('theta_2dot', [1 8],'real');
q=[q1(t); q2(t); q3(t); q4(t); q5(t); q6(t) ;q7(t); q8(t)]
for i=1:8
q_dot(i)=diff(q(i),t);
end
%%

assumeAlso(diff(q(1),t,t) ,'real');
assumeAlso(diff(q(1),t) ,'real');
assumeAlso(diff(q1(t),t,t) ,'real');
assumeAlso(diff(q1(t),t) ,'real');
assumeAlso(q_dot(1) ,'real');

assumeAlso(diff(q(2),t,t) ,'real');
assumeAlso(diff(q(2),t) ,'real');
assumeAlso(diff(q2(t),t,t) ,'real');
assumeAlso(diff(q2(t),t) ,'real');
assumeAlso(q_dot(2) ,'real');


assumeAlso(diff(q(3),t,t) ,'real');
assumeAlso(diff(q(3),t) ,'real');
assumeAlso(diff(q3(t),t,t) ,'real');
assumeAlso(diff(q3(t),t) ,'real');
assumeAlso(q_dot(3) ,'real');


assumeAlso(diff(q(4),t,t) ,'real');
assumeAlso(diff(q(4),t) ,'real');
assumeAlso(diff(q4(t),t,t) ,'real');
assumeAlso(diff(q4(t),t) ,'real');
assumeAlso(q_dot(4) ,'real');


assumeAlso(diff(q(5),t,t) ,'real');
assumeAlso(diff(q(5),t) ,'real');
assumeAlso(diff(q5(t),t,t) ,'real');
assumeAlso(diff(q5(t),t) ,'real');
assumeAlso(q_dot(5) ,'real');


assumeAlso(diff(q(6),t,t) ,'real');
assumeAlso(diff(q(6),t) ,'real');
assumeAlso(diff(q6(t),t,t) ,'real');
assumeAlso(diff(q6(t),t) ,'real');
assumeAlso(q_dot(6) ,'real');


assumeAlso(diff(q(7),t,t) ,'real');
assumeAlso(diff(q(7),t) ,'real');
assumeAlso(diff(q7(t),t,t) ,'real');
assumeAlso(diff(q7(t),t) ,'real');
assumeAlso(q_dot(7) ,'real');

assumeAlso(diff(q(8),t,t) ,'real');
assumeAlso(diff(q(8),t) ,'real');
assumeAlso(diff(q8(t),t,t) ,'real');
assumeAlso(diff(q8(t),t) ,'real');
assumeAlso(q_dot(8) ,'real');

%%
K=0.5*q_dot*M*q_dot';
L=(K-P);

%%
L=subs(L,[theta(1),theta(2),theta(3),theta(4),theta(5),theta(6),theta(7),theta(8)],[0, q2(t), q3(t), q4(t), q5(t), q6(t) ,q7(t),0]);
M=subs(M,[theta(1),theta(2),theta(3),theta(4),theta(5),theta(6),theta(7),theta(8)],[0, q2(t), q3(t), q4(t), q5(t), q6(t) ,q7(t),0]);
theta1=0;
theta2=q2(t);
theta3=q3(t);
theta4=q4(t);
theta5=q5(t);
theta6=q6(t);
theta7=q7(t);
theta8=0;

L=subs(L,diff(q1(t),t),0);
L=subs(L,diff(q8(t),t),0);

%%
 [C,T]=coeffs(L);
    C=round(C,3);
    L=(dot(C,T));
%%
L=((L));
M=((M));

for i=2:7
    L1(i-1)=diff(L,q_dot(i));


    L3(i-1)=diff(L,q(i));
end
for i=1:6
        L2(i)=diff(L1(i)',t);

end
for i=1:6
    i
    tao(i)=L2(i)-L3(i);
    [C,T]=coeffs(tao(i));
    C=round(C,3);
    tao(i)=(dot(C,T));
end
%%
MM(:,:)=M(2:7,2:7)
for ii=1:1:36
    [C,T]=coeffs(MM(ii));
    C=round(C,3);
    MM(ii)=(dot(C,T));
end
tao2=tao';
tao3=tao';

tao2=subs(tao2,diff(q2(t), t, t),0);
tao2=subs(tao2,[diff(q3(t), t, t),diff(q4(t), t, t)],[0,0]);
tao2=subs(tao2,[diff(q5(t), t, t),diff(q6(t), t, t),diff(q7(t), t, t)],[0,0,0]);
tao2=subs(tao2,g,0);
VV=tao2;
tao3=subs(tao3,[diff(q2(t), t, t),diff(q2(t), t)],[0,0]);
tao3=subs(tao3,[diff(q3(t), t, t),diff(q4(t), t, t),diff(q3(t), t),diff(q4(t), t)],[0,0,0,0]);
tao3=subs(tao3,[diff(q5(t), t, t),diff(q6(t), t, t),diff(q7(t), t, t),diff(q5(t), t),diff(q6(t), t),diff(q7(t), t)],[0,0,0,0,0,0]);
GG=tao3;

   matlabFunctionBlock('ali/M',MM);
   matlabFunctionBlock('ali/V',VV);
   matlabFunctionBlock('ali/G',GG);