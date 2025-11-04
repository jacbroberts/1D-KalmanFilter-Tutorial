%standard deviation of measurements
R_x = 0.0045;
R_v = 0.0011;
R_y = 0.3;
R_yv = 0.0260;

%generate random process data with given noise

x = repmat([8 0 0 0],500,1);


%generate random measuremet data with given noise
z = [x(:,1)' + randn(1,500)*R_x;
    x(:,2)' + randn(1,500)*R_v;
    x(:,3)' + randn(1,500)*R_y;
    x(:,4)' + randn(1,500)*R_yv];
%%
baseline_x_rmse = sqrt(sum((x(:,1) - z(1,:)').^2)/500);
baseline_xv_rmse = sqrt(sum((x(:,2) - z(2,:)').^2)/500);
%%
I = eye(4); %identity matrix
R = [R_x^2 0 0 0; 0 R_v^2 0 0; 0 0 R_y^2 0; 0 0 0 R_yv^2]; %sensor noise covariance matrix
Q = I*0; %process noise covariance matrix. 0 because actual state is constant
H = I; %Observation matrix

% x_hat = [long_dist; long_velocity]
dt = 0.01;
F = [1 dt 0 0;
    0 1 0 0;
    0 0 1 dt;
    0 0 0 1]; %State transition matrix

P = I * 0.1; %initial Estimate Covariance
x_hat = [0; 0; 0; 0]; %initial Estimate

x_f = zeros(500,1);
xv_f = zeros(500,1);
y_f = zeros(500,1);
yv_f = zeros(500,1);
%%
for t = 1:500
    %predict
    x_hat = F*x_hat;
    P = F*P*F' + Q;

    %update
    K = P*H' / (H*P*H' + R);
    x_hat = x_hat + K*(z(:,t) - H*x_hat);
    P = (I - K*H)*P*(I-K*H)' + K*R*K';

    x_f(t) = x_hat(1);
    xv_f(t) = x_hat(2);
    y_f(t) = x_hat(3);
    yv_f(t) = x_hat(4);
end
%%
scatter(y_f,x_f,[],1:500,"filled")
colorbar;

%%

filter_x_rmse = sqrt(sum((x(:,1) - x_f).^2)/500);
filter_xv_rmse = sqrt(sum((x(:,2) - xv_f).^2)/500);