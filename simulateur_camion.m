clear; close all; clc;

%% Parametres du vehicule : camion porteur 2 essieux charge (valeurs estimees)
veh.m  = 18000;     % masse du vehicule [kg] (19 t de PTAC, presque plein)
%Iz estime comme un parallelepipede de 9 m x 2,5 m : m*(9^2+2.5^2)/12 = 131 000
veh.Iz = 130000;    % moment d'inertie en lacet [kg.m^2]
%empattement 5 m, CdG vers l'arriere : 40% de la charge sur l'avant (7,1 t) et 60% sur l'arriere (10,6 t)
veh.Lf = 3.0;       % distance CdG - essieu avant [m]
veh.Lr = 2.0;       % distance CdG - essieu arriere [m]
%rigidites : environ 0,12 par deg de la charge par pneu
%avant 2 pneus de 35 kN -> 2 x 240 kN/rad, arriere 4 pneus (roues jumelees) de 26 kN -> 4 x 200 kN/rad
veh.Cf = 450000;    % rigidite de derive avant [N/rad]
veh.Cr = 800000;    % rigidite de derive arriere [N/rad]
veh.L  = veh.Lf + veh.Lr;   % empattement [m]
veh.g  = 9.81;      % pesanteur [m.s-2]

%rapport de direction estimé : environ 2,75 tours de volant (990 deg) pour 45 deg de braquage roue -> 990/45 = 22
veh.rapport = 22;

sols = {'Asphalte sec', 'Asphalte mouille', 'Paves mouilles', 'Neige', 'Verglas'};

%% Interface
fig = figure('Name', 'Simulateur camion', 'NumberTitle', 'off', ...
             'Position', [50 50 1400 680]);

%Paramètres modifiables
uicontrol('Style', 'text', 'Position', [20 620 160 20], 'String', 'Angle au volant (deg)', 'HorizontalAlignment', 'left');
h.volant = uicontrol('Style', 'edit', 'Position', [190 620 70 22], 'String', '90');

uicontrol('Style', 'text', 'Position', [20 585 160 20], 'String', 'Rapport de direction (fixe)', 'HorizontalAlignment', 'left');
uicontrol('Style', 'text', 'Position', [190 585 70 20], 'String', num2str(veh.rapport));

uicontrol('Style', 'text', 'Position', [20 550 160 20], 'String', 'Vitesse (km/h)', 'HorizontalAlignment', 'left');
h.vitesse = uicontrol('Style', 'edit', 'Position', [190 550 70 22], 'String', '50');

uicontrol('Style', 'text', 'Position', [20 515 160 20], 'String', 'mu (pneu sature)', 'HorizontalAlignment', 'left');
h.mu = uicontrol('Style', 'edit', 'Position', [190 515 70 22], 'String', '1');

uicontrol('Style', 'text', 'Position', [20 480 160 20], 'String', 'Sol (Kiencke-Nielsen)', 'HorizontalAlignment', 'left');
h.sol = uicontrol('Style', 'popupmenu', 'Position', [190 480 120 22], 'String', sols);

uicontrol('Style', 'text', 'Position', [20 445 160 20], 'String', 'Duree (s)', 'HorizontalAlignment', 'left');
h.duree = uicontrol('Style', 'edit', 'Position', [190 445 70 22], 'String', '10');

hBouton = uicontrol('Style', 'pushbutton', 'Position', [20 400 240 30], 'String', 'Simuler', ...
                    'FontWeight', 'bold');

%Zone de texte pour les resultats
h.texte = uicontrol('Style', 'text', 'Position', [20 40 300 340], 'String', '', ...
                    'HorizontalAlignment', 'left', 'FontSize', 9);

%Graphes
h.axTraj   = axes('Position', [0.28 0.57 0.32 0.37]);
h.axLacet  = axes('Position', [0.66 0.57 0.32 0.37]);
h.axDerive = axes('Position', [0.28 0.08 0.32 0.37]);
h.axVy     = axes('Position', [0.66 0.08 0.32 0.37]);

%le callback est defini apres les axes sinon h ne les contient pas
set(hBouton, 'Callback', @(src, evt) simulation(h, veh));

%premiere simulation avec les valeurs par defaut
simulation(h, veh);


%% Fonction de simulation (appelee par le bouton)
function simulation(h, veh)

m = veh.m; Iz = veh.Iz; Lf = veh.Lf; Lr = veh.Lr;
Cf = veh.Cf; Cr = veh.Cr; L = veh.L; g = veh.g;

%Lecture des parametres
angleVolant = str2double(get(h.volant, 'String'));
rapport     = veh.rapport;
vitesse     = str2double(get(h.vitesse, 'String'));
mu          = str2double(get(h.mu, 'String'));
numSol      = get(h.sol, 'Value');
Tf          = str2double(get(h.duree, 'String'));

dt = 0.01;
t  = 0:dt:Tf;
N  = length(t);

u    = vitesse/3.6 * ones(1, N);                    % vitesse [m/s]
beta = angleVolant/rapport*pi/180 * ones(1, N);     % braquage roue [rad]

%% Modele cinematique
Delta  = atan(Lr * tan(beta) / L);
dTheta = u .* cos(Delta) / L .* tan(beta);

Xg = zeros(1, N);
Yg = zeros(1, N);
theta = zeros(1, N);
for k = 1:N-1
    theta(k+1) = theta(k) + dTheta(k) * dt;
    Xg(k+1) = Xg(k) + u(k) * cos(theta(k) + Delta(k)) * dt;
    Yg(k+1) = Yg(k) + u(k) * sin(theta(k) + Delta(k)) * dt;
end
vy1 = u.*sin(Delta);

%% Stabilité
Epsilon = Lr*Cr - Lf*Cf;
if Epsilon < 0
    u_crit = sqrt((L^2*Cf*Cr)/(m*(Lf*Cf-Lr*Cr)));
    txtStab = ['Survireur, u crit = ' num2str(u_crit*3.6, '%.0f') ' km/h'];
else
    txtStab = 'Sous-vireur : stable';
end

%% Modèle dynamique linéaire
calcA = @(u) [ -(Lf^2*Cf + Lr^2*Cr)/(u*Iz),     (Lr*Cr - Lf*Cf)/Iz ;
               (Lr*Cr - Lf*Cf)/(m*u^2) - 1,     -(Cf + Cr)/(m*u)   ];
calcB = @(u) [ Lf*Cf/Iz ;
               Cf/(m*u) ];

x = zeros(2,N);
for k = 1:N-1
    x(:,k+1) = x(:,k) + dt*(calcA(u(k))*x(:,k) + calcB(u(k))*beta(k));
end
dThetaDyn = x(1,:);
deltaDyn  = x(2,:);
deltaR = deltaDyn - Lr * dThetaDyn ./ u;
deltaF = deltaDyn + Lf * dThetaDyn ./ u - beta;
vy1Dyn = u.*sin(deltaDyn);

XgDyn = zeros(1, N);
YgDyn = zeros(1, N);
thetaDyn = zeros(1, N);
for k = 1:N-1
    thetaDyn(k+1) = thetaDyn(k) + dThetaDyn(k) * dt;
    XgDyn(k+1) = XgDyn(k) + u(k) * cos(thetaDyn(k) + deltaDyn(k)) * dt;
    YgDyn(k+1) = YgDyn(k) + u(k) * sin(thetaDyn(k) + deltaDyn(k)) * dt;
end

%% Modèle saturé
Fzf = m*g*Lr/L;
Fzr = m*g*Lf/L;
effortMaxAvant   = mu*Fzf;
effortMaxArriere = mu*Fzr;

xSat = NaN(2,N);
xSat(:,1) = [0; 0];
tqSat = 0;   % instant du tete a queue (0 si pas de tete a queue)
for k = 1:N-1
    dThetaSatK = xSat(1,k);
    deltaSatK  = xSat(2,k);
    deltaFSatK = deltaSatK + Lf*dThetaSatK/u(k) - beta(k);
    deltaRSatK = deltaSatK - Lr*dThetaSatK/u(k);

    %au dela de 30 deg les hypotheses petits angles ne sont plus valables
    if abs(deltaFSatK) > 30*pi/180 || abs(deltaRSatK) > 30*pi/180
        tqSat = t(k);
        break
    end

    F_fSat = max(min(-Cf*deltaFSatK, effortMaxAvant), -effortMaxAvant);
    F_rSat = max(min(-Cr*deltaRSatK, effortMaxArriere), -effortMaxArriere);

    ddThetaSat = (Lf*F_fSat - Lr*F_rSat)/Iz;
    dDeltaSat  = (F_fSat + F_rSat)/(m*u(k)) - dThetaSatK;
    xSat(:,k+1) = xSat(:,k) + dt*[ddThetaSat ; dDeltaSat];
end
dThetaSat = xSat(1,:);
deltaSat  = xSat(2,:);
deltaRSat = deltaSat - Lr * dThetaSat ./ u;
deltaFSat = deltaSat + Lf * dThetaSat ./ u - beta;
vy1Sat = u.*sin(deltaSat);

XgSat = NaN(1, N); XgSat(1) = 0;
YgSat = NaN(1, N); YgSat(1) = 0;
thetaSat = zeros(1, N);
for k = 1:N-1
    if isnan(dThetaSat(k+1))
        break
    end
    thetaSat(k+1) = thetaSat(k) + dThetaSat(k) * dt;
    XgSat(k+1) = XgSat(k) + u(k) * cos(thetaSat(k) + deltaSat(k)) * dt;
    YgSat(k+1) = YgSat(k) + u(k) * sin(thetaSat(k) + deltaSat(k)) * dt;
end

%% Modèle de Kiencke et Nielsen
%        c1       c2        c3
coefKN = [1.2801   23.99     0.52  ;   % asphalte sec
          0.857    33.822    0.347 ;   % asphalte mouillé
          0.4004   33.708    0.1204;   % pavés mouillés
          0.1946   94.129    0.0646;   % neige
          0.05     306.39    0     ];  % verglas
c4 = 0.03;
c  = coefKN(numSol, :);
muKN = @(s, v) (c(1)*(1 - exp(-c(2)*s)) - c(3)*s) .* exp(-c4*s.*v);

xKN = NaN(2, N);
xKN(:,1) = [0; 0];
tqKN = 0;
for k = 1:N-1
    dThetaK = xKN(1, k);
    deltaK  = xKN(2, k);
    deltaFK = deltaK + Lf*dThetaK/u(k) - beta(k);
    deltaRK = deltaK - Lr*dThetaK/u(k);

    if abs(deltaFK) > 30*pi/180 || abs(deltaRK) > 30*pi/180
        tqKN = t(k);
        break
    end

    F_fKN = -sign(deltaFK) * muKN(abs(deltaFK), u(k)) * Fzf;
    F_rKN = -sign(deltaRK) * muKN(abs(deltaRK), u(k)) * Fzr;

    ddThetaKN = (Lf*F_fKN - Lr*F_rKN)/Iz;
    dDeltaKN  = (F_fKN + F_rKN)/(m*u(k)) - dThetaK;
    xKN(:, k+1) = xKN(:, k) + dt*[ddThetaKN ; dDeltaKN];
end
dThetaKN = xKN(1,:);
deltaKN  = xKN(2,:);
deltaRKN = deltaKN - Lr * dThetaKN ./ u;
deltaFKN = deltaKN + Lf * dThetaKN ./ u - beta;
vy1KN = u.*sin(deltaKN);

XgKN = NaN(1, N); XgKN(1) = 0;
YgKN = NaN(1, N); YgKN(1) = 0;
thetaKN = zeros(1, N);
for k = 1:N-1
    if isnan(dThetaKN(k+1))
        break
    end
    thetaKN(k+1) = thetaKN(k) + dThetaKN(k) * dt;
    XgKN(k+1) = XgKN(k) + u(k) * cos(thetaKN(k) + deltaKN(k)) * dt;
    YgKN(k+1) = YgKN(k) + u(k) * sin(thetaKN(k) + deltaKN(k)) * dt;
end

%% Affichage (deg, deg/s, km/h)
leg = {'Cinematique', 'Pneu lineaire', 'Pneu sature', 'Kiencke-Nielsen'};

%Trajectoire
axes(h.axTraj); cla; hold on;
plot(Xg, Yg, '--', 'LineWidth', 1.5);
plot(XgDyn, YgDyn, XgSat, YgSat, XgKN, YgKN, 'LineWidth', 1.5);
hold off; axis equal; grid on;
xlabel('X_0 (m)'); ylabel('Y_0 (m)');
title('Trajectoire du CdG');
legend(leg, 'Location', 'best');

%Vitesse de lacet
axes(h.axLacet); cla; hold on;
plot(t, dTheta*180/pi, '--', 'LineWidth', 1.5);
plot(t, dThetaDyn*180/pi, t, dThetaSat*180/pi, t, dThetaKN*180/pi, 'LineWidth', 1.5);
hold off; grid on;
xlabel('t (s)'); ylabel('d\theta/dt (deg/s)');
title('Vitesse de lacet');
legend(leg, 'Location', 'best');

%Angles de dérive
axes(h.axDerive); cla; hold on;
set(gca, 'ColorOrderIndex', 2);   % memes couleurs que les autres graphes
plot(t, deltaF*180/pi, t, deltaFSat*180/pi, t, deltaFKN*180/pi, 'LineWidth', 1.5);
set(gca, 'ColorOrderIndex', 2);
plot(t, deltaR*180/pi, ':', t, deltaRSat*180/pi, ':', t, deltaRKN*180/pi, ':', 'LineWidth', 1.5);
hold off; grid on;
xlabel('t (s)'); ylabel('Angle de derive (deg)');
title('Derive avant (trait plein) et arriere (pointilles)');
legend('lineaire', 'sature', 'Kiencke-Nielsen', 'Location', 'best');

%Vitesse latérale dans R1
axes(h.axVy); cla; hold on;
plot(t, vy1*3.6, '--', 'LineWidth', 1.5);
plot(t, vy1Dyn*3.6, t, vy1Sat*3.6, t, vy1KN*3.6, 'LineWidth', 1.5);
hold off; grid on;
xlabel('t (s)'); ylabel('v_{y1} (km/h)');
title('Vitesse laterale du CdG (repere R_1)');
legend(leg, 'Location', 'best');

%% Resultats
if tqSat > 0
    txtSat = ['tete a queue a t = ' num2str(tqSat) ' s'];
else
    txtSat = [num2str(dThetaSat(end)*180/pi, '%.2f') ' deg/s'];
end
if tqKN > 0
    txtKN = ['tete a queue a t = ' num2str(tqKN) ' s'];
else
    txtKN = [num2str(dThetaKN(end)*180/pi, '%.2f') ' deg/s'];
end

resultats = {
    ['Braquage roue : ' num2str(beta(1)*180/pi, '%.2f') ' deg']
    ''
    ['Epsilon = ' num2str(Epsilon) ' N']
    txtStab
    ''
    'Vitesse de lacet finale :'
    ['  cinematique : ' num2str(dTheta(end)*180/pi, '%.2f') ' deg/s']
    ['  lineaire : ' num2str(dThetaDyn(end)*180/pi, '%.2f') ' deg/s']
    ['  sature : ' txtSat]
    ['  Kiencke-Nielsen : ' txtKN]
    ''
    ['Derive avant lineaire : ' num2str(deltaF(end)*180/pi, '%.2f') ' deg']
    ['Derive arriere lineaire : ' num2str(deltaR(end)*180/pi, '%.2f') ' deg']
    ['Vitesse laterale lineaire : ' num2str(vy1Dyn(end)*3.6, '%.2f') ' km/h']
    };
set(h.texte, 'String', resultats);

end
