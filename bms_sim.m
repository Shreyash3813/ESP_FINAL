%% bms_sim.m  -  13S 48 V / 100 Ah Li-ion pack, gentle vs aggressive load
% Run:  bms_sim        -> writes simulink_bms.json next to this file.
% Simulink: paste simulate_pack() into a MATLAB Function block (Ts = 1 s,
% input Pload, outputs V,I,T,SoC,SoH,trip) or call it from a For-Iterator.
clear; clc;

P = struct('Ns',13,'Cn',100,'R0',0.02,'Vmax',54.6,'Vmin',40.0, ...
           'Imax',100,'Tmax',45,'Rth',0.3,'Cth',20000, ...
           'EFCeol',1500,'EFCO2',0.675,'Tamb',30,'SoC0',0.60, ...
           'SoCmin',0.05,'dt',1,'N',3600);

profiles = struct('name',{'gentle','aggressive'}, 'Pload',{1000,4800});
out = struct('params',P,'profiles',[]);

for k = 1:numel(profiles)
    r = simulate_pack(profiles(k).Pload, P);
    r.name = profiles(k).name;  r.Pload = profiles(k).Pload;
    out.profiles = [out.profiles; r]; %#ok<AGROW>
    fprintf('%-10s I=%.1fA  sag=%.2fV  Qjoule=%.1fW  Tend=%.1fC  SoC=%.1f%%  trip=%s\n', ...
        r.name, r.summary.I_avg, r.summary.sag, r.summary.heat_avg, ...
        r.summary.T_end, 100*r.summary.SoC_end, r.summary.trip);
end

fid = fopen('simulink_bms.json','w');
fwrite(fid, jsonencode(out,'PrettyPrint',true)); fclose(fid);
disp('Wrote simulink_bms.json');

%% ------------------------------------------------------------------------
function r = simulate_pack(Pload, P)
    n = P.N; dt = P.dt;
    t = (0:n-1)'; V = zeros(n,1); I = V; T = V; SoC = V; SoH = V; Qj = V;
    T(1) = P.Tamb; SoC(1) = P.SoC0; SoH(1) = 1;
    k_fade = 0.2/(P.EFCeol*P.Cn*3600);      % SoH loss per A*s at 25 C -> 80% at EFCeol
    Edel = 0; Eloss = 0; trip = 'none'; last = n;

    for i = 1:n
        Voc  = P.Ns*(3.3 + 0.65*SoC(i));            % ~48 V at 60 % SoC
        Icmd = min(Pload/Voc, P.Imax);              % current clamp
        V(i) = Voc - Icmd*P.R0;  I(i) = Icmd;  Qj(i) = Icmd^2*P.R0;

        % BMS protections
        if V(i) < P.Vmin,      trip = 'under-voltage';  last = i; break; end
        if T(i) > P.Tmax,      trip = 'over-temperature'; last = i; break; end
        if SoC(i) <= P.SoCmin, trip = 'low-SoC';        last = i; break; end

        Edel  = Edel  + V(i)*I(i)*dt/3.6e6;         % kWh at terminals
        Eloss = Eloss + Qj(i)*dt/3.6e6;             % kWh lost as heat
        if i == n, break; end

        T(i+1)   = T(i) + dt*(Qj(i) - (T(i)-P.Tamb)/P.Rth)/P.Cth;
        SoC(i+1) = SoC(i) - I(i)*dt/(3600*P.Cn*SoH(i));
        SoH(i+1) = SoH(i) - k_fade*abs(I(i))*exp(0.03*(T(i)-25))*dt;
    end

    idx = 1:last;  Edel = max(Edel,1e-9);
    s.I_avg = mean(I(idx));  s.sag = mean(I(idx))*P.R0;  s.heat_avg = mean(Qj(idx));
    s.T_end = T(last);  s.SoC_end = SoC(last);  s.SoH_end = SoH(last);
    s.trip  = trip;  s.t_end = last;  s.E_kWh = Edel;  s.Eloss_kWh = Eloss;
    s.soc_drop_per_kWh = 100*(SoC(1)-SoC(last))/Edel;
    s.fade_per_kWh     = 100*(SoH(1)-SoH(last))/Edel;       % % SoH per kWh

    % Eco / load impact score (0-100)
    heat = min((Eloss/Edel)/0.10,1);  hot = min(max(s.T_end-P.Tamb,0)/15,1);
    fade = min(s.fade_per_kWh/(3*0.2/(P.EFCeol*4.8)*100),1);
    s.score = round(100*(1 - 0.4*heat - 0.3*hot - 0.3*fade));

    % CO2: EV grid emissions vs petrol car over same distance (6 km/kWh, 15 km/L, 2.31 kg/L)
    km = Edel*6;  s.co2_ev = (Edel+Eloss)*P.EFCO2;  s.co2_ice = km/15*2.31;
    s.co2_avoided = s.co2_ice - s.co2_ev;  s.fuel_saved_L = km/15;
    s.efc_to_80 = 0.2/(s.fade_per_kWh/100*4.8);              % EFC until SoH = 80 %
    s.second_life = SoH(last) <= 0.80;

    step = 10;  ii = idx(1:step:end);                       % downsample for the web
    r.t = t(ii); r.V = V(ii); r.I = I(ii); r.T = T(ii);
    r.SoC = 100*SoC(ii); r.SoH = 100*SoH(ii); r.summary = s;
end
