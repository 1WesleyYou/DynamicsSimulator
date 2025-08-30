function delta_L = calc_delta_L_partial_optimal2(J, e, K_p, lambda, L)
% 增加容差检查
if norm(e) < 1e-6
    delta_L = zeros(6, 1);
    return;
end


% 定义目标函数
fun = @(delta_L) norm(normalized(J * delta_L - K_p * e))^2 + lambda^2 * norm(delta_L)^2;

% 初始猜测
delta0 = zeros(6, 1);

% 约束条件（下界与上界）
lb = 54 * ones(6,1) - L;
ub = 104 * ones(6,1) - L;

% 优化选项，采用SQP算法
options = optimoptions('fmincon', 'Display', 'off', 'Algorithm', 'sqp');

% 优化求解
delta_L = transpose(fmincon(fun, delta0, [], [], [], [], lb, ub, [], options));
end

function v = normalized(vini)
ipt = vini(4:6) * 89;
ipt2 = vini(1:3);
v = [ipt2;ipt];
end