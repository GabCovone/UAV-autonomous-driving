function scenari = crea_scenari_grezzi(livello, num_scenari, n_collision, x_max, y_max, z_max, dynamic_obs, z_threshold)

    if nargin < 8, z_threshold = 1.5; end

    scenari = struct();

    num_dyn_obs = dynamic_obs.numero;
    statici = dynamic_obs.statici;
    raggi = dynamic_obs.raggi;

%% DATASET CON TRAIETTORIA SEMPLICE O COMPLESSA E OSTACOLI DINAMICI

%% DATASET ORIGINALE

    disp(['Avvio generazione di ', num2str(num_scenari), ' scenari validi...']);

    valid_count = 0; % Contatore degli scenari validi generati
    attempts = 0;    % Contatore dei tentativi totali
        
    while valid_count < num_scenari
        attempts = attempts + 1;
        fprintf('\n---- Generazione Scenario %d di %d (Tentativo totale %d)...\n', valid_count + 1, num_scenari, attempts);
        
        %try
            % 1. Generazione città
            [v, q_start, q_goal] = crea_citta(false, false, n_collision, x_max, y_max, z_max);
            
            if livello == 1 % utilizzato solo per liv1mod2
                % realizza un 20% di scenari verso l'alto e un 80% di
                % scenari verso il basso
                percentage = 80; % num scenari verso il basso
                if valid_count < num_scenari * (percentage/100)
                    condition = (q_goal(3) < q_start(3)); % i primi % scenari sono in discesa
                else
                    condition = (q_goal(3) > q_start(3)); % i restanti % sono in salita
                end
                if ~condition
                    temp = q_start;
                    q_start = q_goal;
                    q_goal = temp;
                end
            end

            map = pack_struct(v, n_collision, x_max, y_max, z_max, q_start, q_goal);
                  
            % 2. Path Planning
            [waypoints_raw, waypoints_pruned, traguardo_raggiunto] = run_path_planning(false, false, map);
            
            if traguardo_raggiunto
                % 3. Ottimizzazione minimum snap
                [ground_truth_trajectory] = MinimumSnapCorridors_3D(false, false, waypoints_pruned, map);
                
                % 4. Estrazione timeseries
                [sim_pos_des, sim_vel_des, sim_yaw_des] = estrai_timeseries(ground_truth_trajectory);
                
                % --- FILTRO TRAIETTORIE BANALI ---
                % Estraiamo le quote Z dalla traiettoria desiderata
                z_data = sim_pos_des.Data(:, 3);
                
                % Se l'altezza massima raggiunta è troppo vicina a z_threshold, scarta lo scenario
                if max(z_data) < z_threshold
                    disp('⚠️ Traiettoria banale rilevata (Z pressoché costante). Scarto e rigenero.');
                    % Chiude l'ultima figura aperta (quella generata da MinimumSnapCorridors_3D)
                    if ~isempty(get(0, 'CurrentFigure'))
                        close(gcf); 
                    end
                    continue; % Salta il resto e inizia un nuovo tentativo
                end
                
                % 5. Creazione ostacoli dinamici
                dynamic_obstacles = genera_ostacoli_dinamici(sim_pos_des, num_dyn_obs, raggi, statici);
                
                % 6. Salvataggio dei dati nella struttura
                valid_count = valid_count + 1; % Incrementa solo se lo scenario supera tutti i controlli
                
                scenari(valid_count).map = map;
                scenari(valid_count).sim_pos_des = sim_pos_des;
                scenari(valid_count).sim_vel_des = sim_vel_des;
                scenari(valid_count).sim_yaw_des = sim_yaw_des;
                scenari(valid_count).dynamic_obstacles = dynamic_obstacles;
            
                disp('✅ Scenario creato con successo.');
            else
                disp('❌ Scenario non creato, path non raggiunto. Salto al successivo.');
                continue;
            end

    end