%% Script di Generazione Scenari Benchmark allineati alla Letteratura
% Genera dataset di testing compatibili al 100% con SAC_RL_env.slx e get_RL_env.m
% utilizzando i parametri standard dei benchmark UAV 3D in letteratura:
%   - Quota urbana realistica (EASA / FAA U-Space): z_max = 120 m
%   - Densità urbana realistica (copertura areale ~20-30%, FlightBench / AirSim City)
%   - Velocità ostacoli dinamici controllata esplicitamente: v_obs in [3, 10] m/s (ICRA DodgeDrone)
%   - Seed fissi per completa riproducibilità
%
% I dataset vengono salvati in: Reinforcement Learning/Datasets/Benchmark/
% senza sovrascrivere i dataset esistenti L1-L4.

clear; clc; close all;

%% 0. Configurazione percorsi relativi al repository
this_dir = fileparts(mfilename('fullpath'));
repo_root = fileparts(this_dir);
addpath(this_dir);
addpath(fullfile(repo_root, 'Path_planning_globale'));
addpath(fullfile(repo_root, 'Path_planning_globale', 'utility_APF_RRTstar'));
addpath(fullfile(repo_root, 'Path_planning_globale', 'utility_common'));
addpath(fullfile(repo_root, 'Simulazione'));

output_dir = fullfile(this_dir, 'Datasets', 'Benchmark');
if ~exist(output_dir, 'dir')
    mkdir(output_dir);
end

num_scenari = 30; % Numero scenari per ciascun benchmark (standard letteratura: 30-50)

%% Definizione dei 4 Benchmark da Letteratura
benchmarks = {
        % 1. Urban Canyon / Manhattan Grid (copertura ~22-25%, z_max = 120 m, 5 ost. dinamici 3-8 m/s)
    struct('nome', 'bench_urban_manhattan.mat', 'tipo', "manhattan", 'seed', 42, ...
           'x_max', 1000, 'y_max', 1000, 'z_max', 120, ...
           'n_collision', 0, ... % calcolato dalla griglia Manhattan
           'num_dyn_obs', 5, 'v_range', [3.0, 8.0], 'r_range', [2.0, 5.0], 'statici', "no"), ...

    % 2. Urban Dense Cluttered (150 edifici -> copertura ~20%, z_max = 120 m, 5 ost. dinamici 3-8 m/s)
    struct('nome', 'bench_urban_dense.mat', 'tipo', "random_city", 'seed', 43, ...
           'x_max', 1000, 'y_max', 1000, 'z_max', 120, ...
           'n_collision', 150, ...
           'num_dyn_obs', 5, 'v_range', [3.0, 8.0], 'r_range', [2.0, 5.0], 'statici', "no"), ...

    % 3. Dynamic High-Speed (5 ostacoli dinamici a 5-10 m/s, stile ICRA DodgeDrone)
    struct('nome', 'bench_dynamic_fast_5.mat', 'tipo', "random_city", 'seed', 44, ...
           'x_max', 1000, 'y_max', 1000, 'z_max', 120, ...
           'n_collision', 10, ...
           'num_dyn_obs', 5, 'v_range', [5.0, 10.0], 'r_range', [2.0, 5.0], 'statici', "no"), ...

    % 4. Dynamic High-Speed Dense (10 ostacoli dinamici a 5-10 m/s, stile ICRA DodgeDrone)
    struct('nome', 'bench_dynamic_fast_10.mat', 'tipo', "random_city", 'seed', 45, ...
           'x_max', 1000, 'y_max', 1000, 'z_max', 120, ...
           'n_collision', 10, ...
           'num_dyn_obs', 10, 'v_range', [5.0, 10.0], 'r_range', [2.0, 5.0], 'statici', "no")
};

%% Generazione sequenziale
disp('=====================================================================');
disp('  AVVIO GENERAZIONE BENCHMARK DA LETTERATURA (UAV 3D RL)');
disp('=====================================================================');

for b = 1:numel(benchmarks)
    cfg = benchmarks{b};
    fprintf('\n[%d/%d] Generazione %s (tipo=%s, N=%d, v=[%.1f, %.1f] m/s)...\n', ...
        b, numel(benchmarks), cfg.nome, cfg.tipo, num_scenari, cfg.v_range(1), cfg.v_range(2));

    rng(cfg.seed);
    scenari_grezzi = genera_scenari_benchmark(cfg, num_scenari);
    scenari = pad_scenarios_bench(scenari_grezzi);

    out_path = fullfile(output_dir, cfg.nome);
    save(out_path, 'scenari', 'cfg', '-v7.3');
    fprintf('-> Salvato con successo: %s\n', out_path);
end

disp('=====================================================================');
disp('  GENERAZIONE BENCHMARK COMPLETATA!');
disp('=====================================================================');

%% ========================================================================
%  FUNZIONI HELPER
% =========================================================================

function scenari = genera_scenari_benchmark(cfg, num_scenari)
    scenari = struct();
    valid_count = 0;
    attempts = 0;

    while valid_count < num_scenari
        attempts = attempts + 1;
        fprintf('  -> Scenario %d/%d (tentativo %d)...\n', valid_count + 1, num_scenari, attempts);

        try
            if cfg.tipo == "manhattan"
                [v, q_start, q_goal] = genera_mappa_manhattan(cfg.x_max, cfg.y_max, cfg.z_max);
                n_collision = size(v, 3);
            else
                [v, q_start, q_goal] = genera_citta_controllata(cfg.n_collision, cfg.x_max, cfg.y_max, cfg.z_max);
                n_collision = size(v, 3);
            end

            x_max = cfg.x_max; y_max = cfg.y_max; z_max = cfg.z_max;
            map = pack_struct(v, n_collision, x_max, y_max, z_max, q_start, q_goal);

            % Path planning globale identico alla pipeline del progetto
            [~, waypoints_pruned, traguardo_raggiunto] = run_path_planning(false, false, map, 10.0);
            if ~traguardo_raggiunto
                continue;
            end

            ground_truth_trajectory = MinimumSnapCorridors_3D(false, false, waypoints_pruned, map, 5.0);
            [sim_pos_des, sim_vel_des, sim_yaw_des] = estrai_timeseries(ground_truth_trajectory);

            % Filtro traiettorie banali o con quote negative (per overshoot minimo snap)
            z_data = sim_pos_des.Data(:, 3);
            if max(z_data) < 3.0 || min(z_data) < 1.0
                continue;
            end

            % Generazione ostacoli dinamici con velocità controllata (standard letteratura)
            dynamic_obstacles = genera_ostacoli_velocita_controllata( ...
                sim_pos_des, cfg.num_dyn_obs, cfg.r_range, cfg.v_range, cfg.statici);

            valid_count = valid_count + 1;
            scenari(valid_count).map = map;
            scenari(valid_count).sim_pos_des = sim_pos_des;
            scenari(valid_count).sim_vel_des = sim_vel_des;
            scenari(valid_count).sim_yaw_des = sim_yaw_des;
            scenari(valid_count).dynamic_obstacles = dynamic_obstacles;
        catch ME
            warning('Tentativo %d fallito (%s): procedo con il prossimo tentativo.', attempts, ME.message);
            continue;
        end
    end
end

function [v, q_start, q_goal] = genera_mappa_manhattan(x_max, y_max, z_max)
    % Genera una griglia urbana regolare stile Manhattan (canyon urbani)
    % con isolati ~50x50 m separati da strade larghe ~45-55 m (~22-25% copertura).
    margin_border = 60;
    pitch = 100;        % passo centro-centro tra isolati [m]
    block_min = 45;     % lato minimo edificio [m]
    block_max = 55;     % lato massimo edificio [m]

    xs = margin_border : pitch : (x_max - margin_border - block_max);
    ys = margin_border : pitch : (y_max - margin_border - block_max);

    max_b = numel(xs) * numel(ys);
    v = zeros(8, 3, max_b);
    idx = 0;

    for ix = 1:numel(xs)
        for iy = 1:numel(ys)
            % Lascia occasionalmente una piazza (~12% probabilità) per varietà realistica
            if rand() < 0.12
                continue;
            end
            idx = idx + 1;
            lx = block_min + (block_max - block_min) * rand();
            ly = block_min + (block_max - block_min) * rand();
            cx = xs(ix) + (block_max - lx) * rand();
            cy = ys(iy) + (block_max - ly) * rand();

            % Distribuzione altezze realistiche in fascia urbana (30% - 95% di z_max)
            p = rand();
            if p < 0.45
                lz = z_max * (0.25 + 0.25 * rand());
            elseif p < 0.80
                lz = z_max * (0.50 + 0.25 * rand());
            else
                lz = z_max * (0.75 + 0.20 * rand());
            end

            v(:,:,idx) = [
                cx+lx, cy+ly, lz;
                cx,    cy+ly, lz;
                cx,    cy,    lz;
                cx+lx, cy,    lz;
                cx+lx, cy+ly, 0;
                cx,    cy+ly, 0;
                cx,    cy,    0;
                cx+lx, cy,    0
            ];
        end
    end
    v = v(:,:,1:idx);

    [q_start, q_goal] = campiona_start_goal_sicuri(v, x_max, y_max, z_max, 18.0, 50.0);
end

function [v, q_start, q_goal] = genera_citta_controllata(n_req, x_max, y_max, z_max)
    % Genera città randomica con seed preservato (senza rng('shuffle') interno a crea_citta)
    edge_offset = 50;
    min_len = 25;
    max_len = 48;
    overlap_margin = 12;

    creat_center = zeros(n_req, 3);
    lengthxyz    = zeros(n_req, 3);
    v            = zeros(8, 3, n_req);

    i = 1;
    attempts = 0;
    max_attempts = n_req * 150;

    while i <= n_req && attempts < max_attempts
        attempts = attempts + 1;
        cx = edge_offset + (x_max - 2*edge_offset - max_len) * rand();
        cy = edge_offset + (y_max - 2*edge_offset - max_len) * rand();
        lx = min_len + (max_len - min_len) * rand();
        ly = min_len + (max_len - min_len) * rand();

        prob = rand();
        if prob < 0.50
            lz = z_max * (0.20 + 0.25 * rand());
        elseif prob < 0.85
            lz = z_max * (0.45 + 0.30 * rand());
        else
            lz = z_max * (0.75 + 0.20 * rand());
        end

        if i > 1
            esist_min = creat_center(1:i-1, 1:2);
            esist_max = creat_center(1:i-1, 1:2) + lengthxyz(1:i-1, 1:2);
            ov_x = (cx < esist_max(:,1) + overlap_margin) & (cx + lx + overlap_margin > esist_min(:,1));
            ov_y = (cy < esist_max(:,2) + overlap_margin) & (cy + ly + overlap_margin > esist_min(:,2));
            if any(ov_x & ov_y)
                continue;
            end
        end

        creat_center(i,:) = [cx, cy, 0];
        lengthxyz(i,:)    = [lx, ly, lz];
        v(:,:,i) = [
            cx+lx, cy+ly, lz;
            cx,    cy+ly, lz;
            cx,    cy,    lz;
            cx+lx, cy,    lz;
            cx+lx, cy+ly, 0;
            cx,    cy+ly, 0;
            cx,    cy,    0;
            cx+lx, cy,    0
        ];
        i = i + 1;
    end
    v = v(:,:,1:i-1);

    [q_start, q_goal] = campiona_start_goal_sicuri(v, x_max, y_max, z_max, 18.0, 50.0);
end

function [q_start, q_goal] = campiona_start_goal_sicuri(v, x_max, y_max, z_max, margin, offset)
    min_dist = min(x_max, y_max) * 0.55;
    z_min_sg = 3.0;
    z_max_sg = z_max * 0.65;

    while true
        % Trova start libero
        while true
            q_start = [offset + (x_max - 2*offset)*rand(), ...
                       offset + (y_max - 2*offset)*rand(), ...
                       z_min_sg + (z_max_sg - z_min_sg)*rand()];
            if ~is_colliding(q_start, v, margin)
                break;
            end
        end

        % Trova goal libero a distanza >= min_dist
        for k = 1:500
            q_goal = [offset + (x_max - 2*offset)*rand(), ...
                      offset + (y_max - 2*offset)*rand(), ...
                      z_min_sg + (z_max_sg - z_min_sg)*rand()];
            if ~is_colliding(q_goal, v, margin) && norm(q_start - q_goal) >= min_dist
                return;
            end
        end
    end
end

function dyn_obs = genera_ostacoli_velocita_controllata(sim_pos_des, num_dyn_obs, r_range, v_range, statici)
    % Genera ostacoli sferici mobili con VELOCITÀ ESPLICITA v_mag in [v_min, v_max] m/s,
    % calcolando p0 = punto_impatto - v * tempo_impatto (a differenza di distanza fissa 30 m).
    if num_dyn_obs == 0
        dyn_obs = struct('p0', [0 0 0], 'v', [0 0 0], 'radius', 0);
        return;
    end

    dyn_obs = struct('p0', cell(1, num_dyn_obs), 'v', cell(1, num_dyn_obs), 'radius', cell(1, num_dyn_obs));
    num_samples = length(sim_pos_des.Time);

    % Spaziatura minima tra i punti di impatto per distribuire gli ostacoli lungo la rotta
    i_min = round(0.18 * num_samples);
    i_max = round(0.82 * num_samples);
    idx_grid = round(linspace(i_min, i_max, num_dyn_obs));
    jitter = max(1, round(0.04 * num_samples));

    for k = 1:num_dyn_obs
        idx_target = min(i_max, max(i_min, idx_grid(k) + randi([-jitter, jitter])));
        punto_impatto = sim_pos_des.Data(idx_target, :);
        tempo_impatto = sim_pos_des.Time(idx_target);

        if statici == "si"
            isStatic = true;
        elseif statici == "no"
            isStatic = false;
        else
            isStatic = logical(randi([0 1]));
        end

        if isStatic
            v_vec = [0, 0, 0];
            p0 = punto_impatto;
        else
            % Direzione di provenienza prevalentemente laterale/frontale nel piano orizzontale
            % con piccola componente verticale (evita sfere che emergono dal sottosuolo)
            dir_xy = randn(1, 2);
            dir_xy = dir_xy / (norm(dir_xy) + 1e-8);
            dz = -0.25 + 0.50 * rand(); % inclinazione verticale moderata
            dir_vec = [dir_xy, dz];
            dir_vec = dir_vec / norm(dir_vec);

            v_mag = v_range(1) + (v_range(2) - v_range(1)) * rand();
            v_vec = double(dir_vec * v_mag);
            p0 = double(punto_impatto - v_vec * tempo_impatto);
        end

        dyn_obs(k).p0     = p0;
        dyn_obs(k).v      = v_vec;
        dyn_obs(k).radius = r_range(1) + (r_range(2) - r_range(1)) * rand();
    end
end

function scenari_padded = pad_scenarios_bench(scenari)
    scenari_padded = scenari;
    MAX_STEPS = max(arrayfun(@(s) s.sim_pos_des.Length, scenari_padded));

    for i = 1:length(scenari_padded)
        % Padding ostacoli dinamici a 10 (richiesto da Fast Restart Simulink)
        num_obs = length(scenari_padded(i).dynamic_obstacles);
        for k = (num_obs + 1):10
            scenari_padded(i).dynamic_obstacles(k).p0 = [0 0 0];
            scenari_padded(i).dynamic_obstacles(k).v = [0 0 0];
            scenari_padded(i).dynamic_obstacles(k).radius = 0;
        end

        % Padding timeseries alla lunghezza massima
        len_curr = scenari_padded(i).sim_pos_des.Length;
        missing = MAX_STEPS - len_curr;
        if missing > 0
            t_c   = scenari_padded(i).sim_pos_des.Time;
            pos_c = scenari_padded(i).sim_pos_des.Data;
            vel_c = scenari_padded(i).sim_vel_des.Data;
            yaw_c = scenari_padded(i).sim_yaw_des.Data;

            dt = t_c(2) - t_c(1);
            t_pad   = (t_c(end) + dt : dt : t_c(end) + dt * missing)';
            pos_pad = repmat(pos_c(end, :), missing, 1);
            vel_pad = zeros(missing, 3);
            yaw_pad = repmat(yaw_c(end, :), missing, 1);

            scenari_padded(i).sim_pos_des = timeseries([pos_c; pos_pad], [t_c; t_pad]);
            scenari_padded(i).sim_vel_des = timeseries([vel_c; vel_pad], [t_c; t_pad]);
            scenari_padded(i).sim_yaw_des = timeseries([yaw_c; yaw_pad], [t_c; t_pad]);
        end
    end
end
