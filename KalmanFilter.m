%standard deviation of measurements
R_x = 0.0045;
R_v = 0.0011;

%generate random process data with given noise

x = repmat([8 0],500,1);


%generate random measuremet data with given noise
z = [x(:,1) + randn(500,1)*R_x x(:,2) + randn(500,1)*R_v];
%%
baseline_x_rmse = sqrt(sum((x(:,1) - z(:,1)).^2)/500);
baseline_xv_rmse = sqrt(sum((x(:,2) - z(:,2)).^2)/500);

I = eye(2); %identity matrix
R = [R_x^2 0; 0 R_v^2]; %sensor noise covariance matrix
Q = I*0; %process noise covariance matrix. 0 because actual state is constant
H = I; %Observation matrix

% x_hat = [long_dist; long_velocity]
dt = 0.01;
F = [1 dt;
    0 1]; %State transition matrix

P = I * 0.1; %initial Estimate Covariance
x_hat = [0; 0]; %initial Estimate

x_f = zeros(500,1);
xv_f = zeros(500,1);
%%
for t = 1:500
    %predict
    x_hat = F*x_hat;
    P = F*P*F' + Q;

    %update
    K = P*H' / (H*P*H' + R);
    x_hat = x_hat + K*(z(t,:)' - H*x_hat);
    P = (I - K*H)*P*(I-K*H)' + K*R*K';

    x_f(t) = x_hat(1);
    xv_f(t) = x_hat(2);
end
%%
plot(x(:,1),"DisplayName","Actual")
hold on
plot(z(:,1),"DisplayName","Measurements")
plot(x_f,"DisplayName","Filter")
legend()
hold off

filter_x_rmse = sqrt(sum((x(:,1) - x_f).^2)/500);
filter_xv_rmse = sqrt(sum((x(:,2) - xv_f).^2)/500);