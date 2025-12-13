
clc; clearvars;

addpath(fileparts(pwd));

robot = KUKA_robot();
nq    = robot.nq;
q0_deg = [81.015661, 41.013066, 0.000000, -73.226981, ...
          0.000000, 65.759954, -8.984339].';
q0     = q0_deg * pi/180;

[StartFrame, Rot] = robot.EE_pose(q0);  


radius    = 100e-3;    
omega0    = 0.8;        
cycleTime = 2*pi/omega0;

dt = 0.02;                       
t  = 0:dt:cycleTime;         
N  = numel(t);

theta = omega0 * t;              

xCenter = StartFrame(1);
yCenter = StartFrame(2);
zConst  = StartFrame(3);

% circle 
X_des = xCenter + radius * cos(theta);
Y_des = yCenter + radius * sin(theta);
Z_des = zConst  + 0 * t;

% path
Cradius = 0.02;
X_c = X_des + Cradius * sin(20*theta);
Y_c = Y_des + Cradius * sin(20*theta);


figure
plot(X_c,Y_c);
hold on
plot(X_des,Y_des);
axis equal






