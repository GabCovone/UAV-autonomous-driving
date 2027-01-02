# UAV-autonomous-driving — Navigazione Autonoma 3D di Quadricottero in Ambiente Urbano

Sistema gerarchico di **path planning globale 3D** e **evitamento ostacoli locale basato su Deep Reinforcement Learning (Soft Actor-Critic)** per quadricotteri autonomi in ambienti urbani con edifici statici e ostacoli dinamici, sviluppato e simulato in **MATLAB/Simulink** su modello fisico a 6 gradi di libertà (6-DoF).

Per la trattazione teorica completa, le formule matematiche e l'analisi dettagliata di tutte le iterazioni sperimentali, fare riferimento a [`docs/NoteProgetto.md`](docs/NoteProgetto.md).

---

## Architettura del Sistema

Il problema di navigazione autonoma 3D è scomposto in due livelli cooperanti:

1. **Path Planning Globale (offline — `Path_planning_globale/`)**:
   - Genera una traiettoria di riferimento collision-free rispetto agli **edifici statici noti** tramite **APF-RRT\*** 3D (`run_apf_rrt_star.m`), **Line-of-Sight Pruning** (`prune_path_los.m`) e ottimizzazione **Minimum Snap** polinomiale di 7° grado tramite `quadprog` (`MinimumSnapCorridors_3D.m`, campionata a 10 Hz).
2. **Path Planning Locale Online (RL — `Reinforcement Learning/`)**:
   - Un agente **Soft Actor-Critic (SAC)** continuo (`get_RL_agent.m`) opera a **10 Hz** (`Ts = 0.1 s`) all'interno dell'ambiente Simulink `SAC_RL_env.slx` (quadricottero 6-DoF con controllori PID a cascata XY/Altitudine/Assetto).
   - **Osservazioni (`267` dim)**: `256` raggi LiDAR sferici (Sfera di Fibonacci, range `50 m`) + velocità lineare in body frame (`3`) + errore di posizione normalizzato in body frame (`3`) + vettore verso il goal `tanh(dp_body / 50)` (`3`) + distanza minima ostacoli senza terreno `d_min` (`1`) + altitudine libera in cono verticale 30° `altitude_norm` (`1`).
   - **Azioni (`3` dim)**: deviazioni residue continue $\Delta \vec{p}_{\text{body}} \in [-7.5, +7.5]^3\text{ m}$, ruotate in world frame e sommate alla traiettoria globale desiderata per schivare ostacoli statici e dinamici non previsti.

---

## Struttura del Repository

```text
UAV-autonomous-driving/
├── README.md
├── docs/
│   ├── NoteProgetto.md                # Documentazione tecnica completa, formule e risultati
│   └── imgs/                          # Diagrammi teorici e schema UAV Subsystem
├── Path_planning_globale/             # Generazione città 3D, APF-RRT*, LoS Pruning, Minimum Snap
├── Simulazione/                       # Modello multirotore base, utility timeseries e init
├── modello_new/                       # Modello quadricottero 6-DoF tunato e controllo XY
├── Reinforcement Learning/
│   ├── SAC_RL_env.slx                 # Ambiente Simulink RL (UAV 6-DoF, LiDAR, reward, terminazione)
│   ├── get_obsInfo_actInfo.m          # Definizione spazio osservazioni (267) e azioni (3)
│   ├── get_RL_agent.m                 # Architettura Actor/Critic MLP e iperparametri SAC
│   ├── get_RL_env.m                   # Wrapper rlSimulinkEnv e ResetFcn (Fast Restart)
│   ├── train_agent.m                  # Script di addestramento SAC con valutazione periodica
│   ├── report_agent.m                 # Valutazione singola con grafici 3D e grafici a torta
│   ├── APFReactiveAgent.m             # Baseline 3D Reactive APF (Khatib) compatibile con SAC_RL_env
│   ├── genera_benchmark_letteratura.m # Generatore dei 4 benchmark standard (30 scenari ciascuno)
│   ├── benchmark_agents.m             # Suite unica di benchmarking (SAC vs APF, ground & no-ground)
│   └── Datasets/                      # Scenari L1-L4, test terreno e Datasets/Benchmark/
├── versioni_agenti/                   # Checkpoint addestrati (v3-v6), curve di training e log
├── reports agenti/                    # Risultati dei test, grafici e report CSV/Markdown
└── Paper/                             # Articoli scientifici di riferimento
```

---

## Requisiti Software

**MATLAB / Simulink:**
- Simulink & Simulink Control Design
- Aerospace Blockset
- Deep Learning Toolbox
- Reinforcement Learning Toolbox
- UAV Toolbox
- Optimization Toolbox (`quadprog`)
- Parallel Computing Toolbox *(opzionale)*

---

## Agenti Principali e Gestione del Terreno nel LiDAR

Durante lo sviluppo è emerso un conflitto strutturale tra l'evitamento ostacoli e l'atterraggio a bassa quota quando il piano del suolo è incluso nei raggi LiDAR (fenomeno noto nella letteratura LiDAR 3D, tipicamente affrontato tramite *ground plane segmentation/removal* come **Patchwork** e **Patchwork++** e separazione delle fasi di volo). Il progetto ha prodotto **due agenti di riferimento complementari**:

| Modello | Modalità LiDAR | Strategia di Training | L1 (20) | L3 (25) | L4 (25) | Note principali |
| :--- | :---: | :--- | :---: | :---: | :---: | :--- |
| **`saved_agent_v5_lv1mod_v1`** *(Best no-ground)* | Senza suolo | `tolleranza_goal = 10 m` in training, testato a `2 m` senza terreno nel LiDAR | **90.0%** | **92.0%** | **84.0%** | Massime prestazioni complessive, `0%` schianti e `0%` fuori rotta; assume rimozione del piano del suolo in pre-processing |
| **`saved_agent_v6b_lv1mod2_v1`** *(Best ground, ep. 3400)* | Con suolo | Dataset `L1_mod2` (80% discesa, 10 edifici), `tolleranza_goal = 2 m`, penalità suolo `< 3 m` | **85.0%** | **88.0%** | **72.0%** | Evitamento attivo del terreno (`0%` schianti a terra) e bassissime collisioni (`0%` L3, `4%` L4), leggermente più conservativo su L4 (`20%` fuori rotta) |

---

## Benchmarking secondo lo Stato dell'Arte

Per confrontare in modo rigoroso e riproducibile **`SAC_v5_lv1mod`** e **`SAC_v6b_lv1mod2`** rispetto allo stato dell'arte senza ricorrere a simulatori esterni pesanti, il repository implementa un protocollo di benchmark ispirato alla letteratura recente su navigazione UAV (*FlightBench*, *Lei et al. 2025*, *Meng et al. 2025*):

### 1. Scenari Benchmark (`genera_benchmark_letteratura.m`)
Tutti i dataset sono generati con **seed fissi**, quota operativa urbana realistica **`z_max = 120 m`** (limite civile EASA/FAA), densità urbana realistica (**20–25%** di copertura) e **velocità degli ostacoli dinamici controllata esplicitamente** ($p_0 = p_{\text{impatto}} - \vec{v}\cdot t_{\text{impatto}}$):

| Dataset (`Datasets/Benchmark/`) | N. Scenari | Ambiente ($1000 \times 1000 \times 120\text{ m}$) | Ostacoli Dinamici (raggio `2–5 m`) | Seed |
| :--- | :---: | :--- | :--- | :---: |
| `bench_urban_manhattan.mat` | 30 | Griglia canyon Manhattan (~22% copertura area utile) | 5 ostacoli a `3.0–8.0 m/s` | `42` |
| `bench_urban_dense.mat` | 30 | Città random densa (fino a 150 edifici) | 5 ostacoli a `3.0–8.0 m/s` | `43` |
| `bench_dynamic_fast_5.mat` | 30 | Campo urbano aperto (10 edifici) | 5 ostacoli a `5.0–10.0 m/s` | `44` |
| `bench_dynamic_fast_10.mat` | 30 | Campo urbano aperto (10 edifici) | 10 ostacoli a `5.0–10.0 m/s` | `45` |

### 2. Baseline Reattiva Classica: 3D Reactive APF (`APFReactiveAgent.m`)
In letteratura (*Lei et al. 2025*, *Meng et al. 2025*), l'**Artificial Potential Field (APF)** (*Khatib, 1986*) rappresenta una baseline reattiva non-DRL di riferimento per validare agenti SAC con sensori LiDAR (mentre altri lavori recenti come *Jin et al. 2025* integrano l'APF direttamente in schemi ibridi SAC–APF). L'APF opera sulle stesse osservazioni locali istantanee ed evidenzia i limiti dei campi potenziali puri (minimi locali, oscillazioni e scarsa adattabilità in ambienti densi o dinamici).

`APFReactiveAgent` eredita da `rl.agent.CustomAgent`, utilizza gli **stessi 256 raggi LiDAR** del SAC nello stesso `SAC_RL_env.slx` e viene valutato in **entrambe le modalità** per un confronto 100% simmetrico:
- `SAC_v5_lv1mod` *(no-ground)* vs `APF_3D_no_ground` *(no-ground)*
- `SAC_v6b_lv1mod2` *(ground)* vs `APF_3D_ground` *(ground)*

### 3. Metriche Estratte (`benchmark_agents.m`)
- **Sicurezza**: *Success Rate (%)*, *Collision Rate (%)*, *Ground Crash Rate (%)*, *Out-of-Route Rate (%)*, *Timeout Rate (%)*, **Minimum Obstacle Clearance ($d_{\min}$)** geometrico esatto da edifici e sfere, **Minimum Ground Clearance ($z_{\min}$)**.
- **Efficienza e Qualità del Moto** *(sui soli episodi di successo nel riepilogo, per singolo episodio nel CSV dettagliato)*: **Path Length Ratio** ($L_{\text{actual}} / L_{\text{ref}}$), **Flight Time** ($T_{\text{actual}}$) e **Time Ratio**, **Smoothness / Mean Jerk** ($\|\dddot{p}\|_2$), **Control Effort** ($\|\Delta \vec{p}\|_2$ medio), **Tracking RMSE** e **Inference Time medio per step (ms)**.

### 4. Risultati del Benchmark (`480` episodi totali, `0` errori)

#### Sintesi Aggregata (120 scenari per modello)

| Modello | Ground | SR (%) | Coll (%) | Ground (%) | Fuori Rotta (%) | Timeout (%) | $d_{\min}$ (m) | $L/L_{\text{ref}}$ | Jerk ($\text{m/s}^3$) | $\|\Delta p\|$ (m) | Inf (ms) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`SAC_v5_lv1mod`** | No | **61.7%** | **18.3%** | 6.7% | **7.5%** | 5.8% | 2.11 | 1.091 | 208.4 | **2.71** | 5.25 |
| **`SAC_v6b_lv1mod2`** | Sì | **50.8%** | 25.8% | 6.7% | 10.0% | 6.7% | **3.89** | 1.098 | 222.6 | 5.77 | 5.29 |
| **`APF_3D_no_ground`** | No | **45.8%** | 34.2% | 7.5% | 7.5% | **5.0%** | 2.33 | **1.083** | **158.7** | 4.40 | **0.56** |
| **`APF_3D_ground`** | Sì | **34.2%** | 37.5% | **5.0%** | 15.0% | 8.3% | 2.41 | 1.099 | 166.4 | 4.16 | 0.96 |

#### Success Rate per Categoria (`N = 30` ciascuna)

| Benchmark | `SAC_v5` *(no-grd)* | `APF_3D` *(no-grd)* | `SAC_v6b` *(grd)* | `APF_3D` *(grd)* |
| :--- | :---: | :---: | :---: | :---: |
| `bench_urban_manhattan` | **46.7%** | 36.7% | 30.0% | 36.7% |
| `bench_urban_dense` | **33.3%** | 20.0% | **26.7%** | 13.3% |
| `bench_dynamic_fast_5` (`5–10 m/s`) | **90.0%** | 70.0% | **66.7%** | 56.7% |
| `bench_dynamic_fast_10` (`5–10 m/s`) | 76.7% | 56.7% | **80.0%** | 30.0% |

**Evidenze principali**:
- **SAC supera APF in entrambe le modalità**: `+15.9 pp` medi senza suolo (`61.7%` vs `45.8%`) e `+16.6 pp` con suolo (`50.8%` vs `34.2%`), arrivando fino a `+50 pp` su `bench_dynamic_fast_10` (`80.0%` vs `30.0%`).
- **Impatto simmetrico del suolo nel LiDAR**: includere il terreno grezzo nei raggi riduce il successo quasi della stessa entità sia in SAC (`-10.9 pp`) sia in APF (`-11.6 pp`), confermando la natura intrinseca del conflitto percettivo e il valore del *ground plane removal* (*Patchwork* / *Patchwork++*).
- **Coerenza con *FlightBench* e *Lei et al. (2025)***: i modelli SAC garantiscono tassi di successo molto più alti su ostacoli dinamici veloci a fronte di un jerk maggiore rispetto all'APF analitico (`208–223` vs `159–166 m/s³`) e soffrono il *distribution shift* nei canyon urbani densi (`26.7%–46.7%`), rimanendo ampiamente real-time (`~5.3 ms/step` su `100 ms`).

---

## Come Eseguire il Benchmark in MATLAB

Dalla cartella `Reinforcement Learning/` (o dalla root del repository):

```matlab
% 1. Genera i 4 dataset benchmark (30 scenari ciascuno, una sola volta)
genera_benchmark_letteratura

% 2. Esegue tutti e 4 i modelli (SAC v5, APF no-ground, SAC v6b, APF ground)
%    commutando automaticamente il LiDAR in memoria e ripristinando SAC_RL_env.slx al termine
benchmark_agents
```

I risultati vengono esportati automaticamente in `reports agenti/benchmark_letteratura/`:
- `benchmark_episodes.csv`: metriche per singolo episodio (`Model`, `LidarGround`, `Dataset`, `ScenarioID`, ...), scritto in blocchi al termine di ogni categoria per ottimizzare I/O e RAM;
- `benchmark_summary.csv` e `benchmark_summary.md`: tabella comparativa aggregata pronta per il report;
- `failed_scenarios.csv`: eventuale log di fallback in caso di errori runtime su singoli episodi.

---

## Bibliografia di Riferimento

### Algoritmi Core e Architettura (`Paper/`)
- **Haarnoja, T., Zhou, A., Abbeel, P., & Levine, S. (2018).** *Soft Actor-Critic: Off-Policy Maximum Entropy Deep Reinforcement Learning with a Stochastic Actor.* Proceedings of the 35th International Conference on Machine Learning (ICML), PMLR 80.
- **Haarnoja, T., Zhou, A., Hartikainen, K., Tucker, G., Ha, S., Tan, J., Kumar, V., Zhu, H., Gupta, A., Abbeel, P., & Levine, S. (2019).** *Soft Actor-Critic Algorithms and Applications.* arXiv:1812.05905v2.
- **Teng, C., & Wang, L. (2024).** *Path planning and trajectory optimization based on an improved RRT algorithm.* Research Square Preprint, DOI: `10.21203/rs.3.rs-4320725/v1`.
- **Meng, W., Zhang, X., Zhou, L., Guo, H., & Hu, X. (2025).** *Advances in UAV Path Planning: A Comprehensive Review of Methods, Challenges, and Future Directions.* Drones, 9(5), 376. DOI: `10.3390/drones9050376`.
- **Boney, R., Kannala, J., & Ilin, A. (2019).** *Regularizing Model-Based Planning with Energy-Based Models.* CoRL 2019 *(riferimento storico fase DEEN)*.
- **LeCun, Y., Chopra, S., Hadsell, R., Ranzato, M., & Huang, F. J. (2006).** *A Tutorial on Energy-Based Learning.* MIT Press *(riferimento storico fase DEEN)*.

### Benchmark UAV, Baseline APF vs DRL e Ground Segmentation (`Paper/`)
- **Khatib, O. (1986).** *Real-Time Obstacle Avoidance for Manipulators and Mobile Robots.* The International Journal of Robotics Research, 5(1), 90–98.
- **Lei, B., Hu, W., Ren, Z., & Ji, S. (2025).** *DRL-Based UAV Autonomous Navigation and Obstacle Avoidance with LiDAR and Depth Camera Fusion.* Aerospace, 12(9), 848. DOI: `10.3390/aerospace12090848` (`aerospace-12-00848-v3.pdf`) — *confronta SAC/SAC-P con LiDAR + Depth Camera contro baseline DRL (DDPG, TD3, PPO, SAC) e non-DRL (**APF** e DWA) a quota costante su ostacoli statici, usando le metriche `SR, CR, OR, TR, ATS, ASDT`*.
- **Jin, F., Ye, Z., Li, M., Xiao, H., Zeng, W., & Wen, L. (2025).** *A New Hybrid Reinforcement Learning with Artificial Potential Field Method for UAV Target Search.* Sensors, 25(9), 2796. DOI: `10.3390/s25092796` (`sensors-25-02796.pdf`) — *propone un framework ibrido SAC–APF confrontato con RL standalone (PPO, TD3, SAC) su scenari con ostacoli statici, confermando la complementarità tra SAC e APF*.
- **Yu, S.-A., Yu, C., Gao, F., Wu, Y., & Wang, Y. (2025).** *FlightBench: Benchmarking Learning-based Methods for Ego-vision-based Quadrotors Navigation.* arXiv:2406.05687v3 (`2406.05687v3.pdf`) — *benchmark 3D per quadricotteri ego-vision (Forest, Maze, Multi-Waypoint) con metriche di successo, tempo di calcolo e jerk; evidenzia le criticità dei metodi learning-based in ambienti confinati con curve strette*.
- **Xu, B., Gao, F., Yu, C., Zhang, R., Wu, Y., & Wang, Y. (2024).** *OmniDrones: An Efficient and Flexible Platform for Reinforcement Learning in Drone Control.* IEEE Robotics and Automation Letters (RA-L), 9(3), 2838–2845. DOI: `10.1109/LRA.2024.3356168` (`OmniDrones_...pdf`) — *piattaforma benchmark RL per il controllo di droni (PPO, SAC, DDPG, ecc.)*.
- **Lim, H., Oh, M., & Myung, H. (2021).** *Patchwork: Concentric Zone-Based Region-Wise Ground Segmentation With Ground Likelihood Estimation Using a 3D LiDAR Sensor.* IEEE Robotics and Automation Letters (RA-L), 6(4), 6458–6465 (`2108.05560v2.pdf`) — *rimozione del piano del terreno in pre-processing LiDAR 3D per piattaforme mobili inclusi UAV (validato su SemanticKITTI)*.
- **Lee, S., Lim, H., & Myung, H. (2022).** *Patchwork++: Fast and Robust Ground Segmentation Solving Partial Under-Segmentation Using 3D Point Cloud.* IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS), pp. 13276–13283 (`2207.11919v2.pdf`) — *estensione adattiva di Patchwork per la separazione ground/non-ground su LiDAR 3D*.
