% sim_motor.m
% Simulación de un motor DC con ODE45

clear; close all; clc;

% --- Parámetros del sistema ---
Ra = 2;        % Resistencia del inducido (ohm)
La = 0.023;    % Inductancia del inducido (H)
Kt = 0.01;     % Constante de torque (N*m/A)
Ke = 0.01;     % Constante de fuerza contraelectromotriz (V*s/rad)
b  = 0.0012;   % Fricción viscosa (N*m*s/rad)
J  = 0.001;    % Momento de inercia del rotor (kg*m^2)
V  = 5;        % Voltaje de entrada (V)

% --- Condiciones iniciales ---
x0 = [0; 0];   % [corriente inicial; velocidad inicial]

% --- Intervalo de simulación ---
tspan = [0 10];

% --- Resolver las ecuaciones diferenciales ---
[t, x] = ode45(@(t, x) motorDC(t, x, Ra, La, Kt, Ke, b, J, V), tspan, x0);

% --- Comprobar resultados ---
disp('Tamaño de salida:');
disp(size(t));
disp(size(x));

% --- Graficar resultados ---
figure;
plot(t, x(:, 2), 'g', 'LineWidth', 1.5);
xlabel('Tiempo (s)');
ylabel('Velocidad (rad/s)');
title('Respuesta de velocidad del motor DC');
grid on;
ylim([0 25]);

% --- Función anidada del modelo del motor ---
function dx = motorDC(t, x, Ra, La, Kt, Ke, b, J, V)
    dx = zeros(2, 1);
    dx(1) = (V - Ra*x(1) - Ke*x(2)) / La;   % di/dt
    dx(2) = (Kt*x(1) - b*x(2)) / J;         % domega/dt
end
