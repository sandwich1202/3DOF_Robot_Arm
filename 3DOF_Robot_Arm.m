% ---------------------------------------------------------
% 3축 수직 다관절 로봇 역기구학 (Inverse Kinematics) 해석
% 작성 기준: 기하학적 풀이 (Geometric Approach)
% ---------------------------------------------------------
clc; clear; close all;

%% 1. 로봇 파라미터 정의 (단위: mm)
d1 = 138.60;  % Base height
a2 = 167.10;  % Link 2 length
a3 = 70.00;   % Link 3 length

% 목표 위치 (End-Effector Position) [x, y, z]
% 테스트를 위해 로봇이 닿을 수 있는 임의의 좌표를 설정.
target_pos = [100, 50, 20]; 

fprintf('목표 좌표: X=%.2f, Y=%.2f, Z=%.2f\n', target_pos);

%% 2. 역기구학 계산 (Inverse Kinematics)

x = target_pos(1);
y = target_pos(2);
z = target_pos(3);

% (1) Theta 1 계산: 베이스 회전
% 단순히 x, y 좌표의 아크탄젠트 값.
theta1 = atan2(y, x);

% (2) 2D 평면 투영 및 거리 계산
% 로봇 팔이 움직이는 평면(r, z')에서의 거리 계산
r = sqrt(x^2 + y^2);        % 베이스에서 목표지점까지의 수평 거리
z_offset = z - d1;          % 어깨 관절(J2) 높이 기준 목표지점의 높이
D = sqrt(r^2 + z_offset^2); % 어깨 관절에서 손끝까지의 직선 거리

% (3) 작업 영역(Workspace) 체크
if D > (a2 + a3)
    error('오류: 목표 지점이 로봇 팔의 최대 길이를 벗어났습니다.');
end

% (4) Theta 3 계산: 팔꿈치 각도 (코사인 제 2법칙 활용)
% 삼각형의 내각 공식 활용
cos_theta3 = (r^2 + z_offset^2 - a2^2 - a3^2) / (2 * a2 * a3);

% acos의 결과는 0 ~ pi 사이입니다.
% 'Elbow Up'(팔을 위로 굽힘)과 'Elbow Down'(아래로 굽힘) 두 가지 해가 존재합니다.
% 여기서는 일반적인 'Elbow Up' 형상(음수 각도)을 선택.

% theta3 = atan2(sqrt(1-cos_theta3^2),cos_theta3); 
theta3 = -acos(cos_theta3);

% (5) Theta 2 계산: 어깨 각도
% beta: 어깨-손끝 직선이 수평면과 이루는 각도
% alpha: 삼각형 내각 (어깨 부분)
beta = atan2(z_offset, r);
alpha = acos((a2^2 + D^2 - a3^2) / (2 * a2 * D));

theta2 = beta + alpha; % Elbow Up인 경우 빼줌.
%theta2 = atan2(a3*sin(theta3),a2+a3*cos_theta3); % Elbow Up인 경우 빼줌.

%% 3. 결과 출력 (Radian -> Degree 변환)
deg1 = rad2deg(theta1);
deg2 = rad2deg(theta2);
deg3 = rad2deg(theta3);

fprintf('\n[계산된 관절 각도]\n');
fprintf('Theta 1: %.2f 도\n', deg1);
fprintf('Theta 2: %.2f 도\n', deg2);
fprintf('Theta 3: %.2f 도\n', deg3);

%% 4. 검증 및 시각화 (Forward Kinematics & Plotting)
% 계산된 각도가 맞는지 그림으로 그려서 확인합니다.

% 각 관절의 위치 계산 (FK)
P0 = [0, 0, 0];
P1 = [0, 0, d1]; % 어깨 관절 위치

% P2 (팔꿈치) 위치: 회전 행렬 적용
c1 = cos(theta1); s1 = sin(theta1);
c2 = cos(theta2); s2 = sin(theta2);
P2 = [
    c1 * a2 * c2;
    s1 * a2 * c2;
    d1 + a2 * s2
];

% P3 (손끝) 위치
c23 = cos(theta2 + theta3); s23 = sin(theta2 + theta3);
P3 = [
    c1 * (a2 * c2 + a3 * c23);
    s1 * (a2 * c2 + a3 * c23);
    d1 + a2 * s2 + a3 * s23
];

% 그래프 그리기
figure('Color', 'w');
plot3([P0(1), P1(1), P2(1), P3(1)], ...
      [P0(2), P1(2), P2(2), P3(2)], ...
      [P0(3), P1(3), P2(3), P3(3)], '-o', 'LineWidth', 2, 'MarkerSize', 10, 'MarkerFaceColor', 'r');
grid on; axis equal;
xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
title('Inverse Kinematics Simulation');

% 목표 지점 표시 (파란 별)
hold on;
plot3(target_pos(1), target_pos(2), target_pos(3), 'b*', 'MarkerSize', 15, 'LineWidth', 2);
legend('Robot Link', 'Target Position');
zlim([0, 500]); % Z축 범위 고정

% 오차 확인
err = norm(P3' - target_pos);
fprintf('\n[검증]\nFK로 계산된 끝점과 목표점 사이 오차: %.4f mm\n', err);