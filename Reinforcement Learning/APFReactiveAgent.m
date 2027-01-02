classdef APFReactiveAgent < rl.agent.CustomAgent
    % APFREACTIVEAGENT Baseline reattiva 3D Artificial Potential Field (Khatib, 1986)
    % compatibile con rlSimulinkEnv / SAC_RL_env.slx (zero modifiche al modello Simulink).
    %
    % Utilizza esattamente gli stessi 256 raggi LiDAR (Sfera di Fibonacci, range 50 m)
    % dell'agente SAC e produce deviazioni residue di posizione in body frame
    % limitate in [-7.5, +7.5]^3 m.
    %
    % Uso:
    %   [obsInfo, actInfo, ~, ~, actLimit] = get_obsInfo_actInfo();
    %   apfAgent = APFReactiveAgent(obsInfo, actInfo, actLimit);
    %   experience = sim(env, apfAgent, simOpts);

    properties
        MaxRange        (1,1) double = 50.0  % Range massimo LiDAR [m]
        InfluenceRadius (1,1) double = 35.0  % Soglia d0 di attivazione repulsiva [m]
        RepulsiveGain   (1,1) double = 18.0  % Guadagno repulsivo (potenziale repulsivo normalizzato)
        VortexGain      (1,1) double = 1.25  % Componente tangenziale per aggirare ostacoli frontali
        MaxAction       (1,1) double = 7.5   % Limite per componente [m]
        NumRays         (1,1) double = 256   % Numero raggi Sfera di Fibonacci
        ZeroActionMode  (1,1) logical = false % Se true, restituisce [0 0 0] (baseline solo PID)
    end

    properties (Access = private)
        RayDirs   % Matrice 3 x NumRays delle direzioni unitarie (world frame, identica a estrai_lidar_scan)
        StepCount (1,1) double = 0
    end

    methods
        function this = APFReactiveAgent(obsInfo, actInfo, actLimit, opts)
            arguments
                obsInfo
                actInfo
                actLimit (3,1) double = [7.5; 7.5; 7.5]
                opts.MaxRange        (1,1) double = 50.0
                opts.InfluenceRadius (1,1) double = 35.0
                opts.RepulsiveGain   (1,1) double = 18.0
                opts.VortexGain      (1,1) double = 1.25
                opts.SampleTime      (1,1) double = 0.1
                opts.NumRays         (1,1) double = 256
                opts.ZeroActionMode  (1,1) logical = false
            end

            this = this@rl.agent.CustomAgent();
            this.ObservationInfo = obsInfo;
            this.ActionInfo      = actInfo;

            this.MaxRange        = opts.MaxRange;
            this.InfluenceRadius = opts.InfluenceRadius;
            this.RepulsiveGain   = opts.RepulsiveGain;
            this.VortexGain      = opts.VortexGain;
            this.MaxAction       = actLimit(1);
            this.SampleTime      = opts.SampleTime;
            this.NumRays         = opts.NumRays;
            this.ZeroActionMode  = opts.ZeroActionMode;

            % Precalcolo direzioni Sfera di Fibonacci (identico a estrai_lidar_scan in SAC_RL_env.slx)
            indices   = 0:(this.NumRays - 1);
            phi       = pi * (3 - sqrt(5));
            z         = 1 - (indices ./ (this.NumRays - 1)) .* 2;
            raggio_xy = sqrt(max(0, 1 - z.^2));
            theta     = phi .* indices;
            this.RayDirs = double([cos(theta) .* raggio_xy; sin(theta) .* raggio_xy; z]);
        end
        function resetStepCounter(this)
            % Metodo dedicato per azzerare il contatore step tra episodi
            % (evita il bug di rl.policy.PolicyInterface/reset su CustomAgent in R2025b)
            this.StepCount = 0;
        end
    end

    methods (Access = protected)
        function action = getActionImpl(this, observation)
            if this.ZeroActionMode
                action = {zeros(1, 3, 'double')};
                this.StepCount = this.StepCount + 1;
                return;
            end

            obs = double(observation{1});
            obs = obs(:)'; % riga [1 x 267]
            rays_norm = obs(1:this.NumRays);
            dists = rays_norm * this.MaxRange; % distanze in metri [1 x 256]

            % Raggi entro il raggio di influenza d0
            d0 = this.InfluenceRadius;
            active = dists < d0;

            if ~any(active)
                delta_world = [0; 0; 0];
            else
                % Campo repulsivo 3D normalizzato su d0 (gradiente di potenziale repulsivo):
                % F_i = k_rep * ((d0 - d_i)/d0)^2 * (d0 / d_i) * (-dir_i), pesato in modo
                % indipendente dal numero di raggi che colpiscono la stessa superficie.
                d_act = max(dists(active), 1.0);
                dirs_act = this.RayDirs(:, active); % 3 x M

                w_ray = ((d0 - d_act) / d0) .^ 2;
                mag   = this.RepulsiveGain .* w_ray .* (d0 ./ d_act);
                % Media pesata direzionale scalata sul raggio più critico (max(mag)),
                % così l'intensità resta coerente sia con 1 sfera sia con una facciata estesa
                f_dir = -dirs_act * mag(:);
                if norm(f_dir) > 1e-6
                    f_rep = (f_dir / norm(f_dir)) * min(max(mag), this.MaxAction * sqrt(3));
                else
                    f_rep = [0; 0; 0];
                end

                % Componente tangenziale orizzontale (vortex/curl APF) per deviare
                % lateralmente anziché frenare frontalmente contro ostacoli in arrivo
                if this.VortexGain > 0 && norm(f_rep(1:2)) > 1e-4
                    tang = [-f_rep(2); f_rep(1); 0];
                    f_rep = f_rep + this.VortexGain * tang;
                end

                % Saturazione per componente entro [-MaxAction, +MaxAction]^3
                delta_world = max(min(f_rep, this.MaxAction), -this.MaxAction);
            end

            % Rotazione da world frame (frame della Sfera di Fibonacci) a body frame,
            % così che il blocco bodyToWorld(delta_pos, sim_yaw_des) in SAC_RL_env.slx
            % ricostruisca esattamente delta_world.
            yaw = this.getCurrentYaw();
            c = cos(yaw);
            s = sin(yaw);
            delta_body = [
                 c * delta_world(1) + s * delta_world(2);
                -s * delta_world(1) + c * delta_world(2);
                 delta_world(3)
            ];

            delta_body = max(min(delta_body, this.MaxAction), -this.MaxAction);
            action = {reshape(double(delta_body), 1, 3)};
            this.StepCount = this.StepCount + 1;
        end

        function action = getActionWithExplorationImpl(this, observation)
            action = getActionImpl(this, observation);
        end

        function action = learnImpl(this, experience) %#ok<INUSD>
            % Baseline deterministica non-learning: nessun aggiornamento pesi
            action = {zeros(1, 3, 'double')};
        end
    end

    methods (Access = private)
        function yaw = getCurrentYaw(this)
            yaw = 0.0;
            try
                sim_yaw_des = evalin('base', 'sim_yaw_des');
                t_curr = this.StepCount * this.SampleTime;
                t_vec = sim_yaw_des.Time;
                y_vec = sim_yaw_des.Data;
                if t_curr <= t_vec(1)
                    yaw = double(y_vec(1));
                elseif t_curr >= t_vec(end)
                    yaw = double(y_vec(end));
                else
                    yaw = double(interp1(t_vec, y_vec, t_curr, 'linear'));
                end
            catch
                % Fallback a 0 se sim_yaw_des non è presente nel base workspace
                yaw = 0.0;
            end
        end
    end
end
