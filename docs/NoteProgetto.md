# Progetto AISE — Navigazione Autonoma 3D di UAV in Ambiente Urbano

## Panoramica

Il progetto affronta il problema del **path planning e dell'evitamento ostacoli 3D** per un quadricottero in ambiente urbano complesso con edifici statici e ostacoli imprevisti (statici o dinamici).

L'architettura adotta un approccio **gerarchico a due livelli**, integrato con un modello dinamico 6-DoF del quadricottero e controllori PID a cascata in Simulink:

1. **Path Planning Globale (offline)**: calcola a priori una traiettoria di riferimento liscia da un punto di partenza $q_{\text{start}}$ a un punto di destinazione $q_{\text{goal}}$, tenendo conto dei soli **ostacoli statici noti** (edifici urbani modellati come parallelepipedi). Combina un algoritmo **APF-RRT\*** 3D, un'ottimizzazione **Line-of-Sight (LoS) pruning** e una generazione di traiettoria **Minimum Snap** polinomiale di 7° grado.
2. **Path Planning Locale (online, Reinforcement Learning)**: un agente addestrato con **Soft Actor-Critic (SAC)** riceve in ingresso le letture di un LiDAR sferico simulato (256 raggi) e lo stato cinematico del drone, producendo a ogni step delle **deviazioni residue di posizione** $\Delta \vec{p}$ in *body frame* da sommare alla traiettoria globale per schivare **ostacoli non previsti** (sfere statiche o in movimento a velocità costante).

> **Nota sull'evoluzione architetturale (DEEN)**: in una prima fase del progetto era stata esplorata l'integrazione di una rete Energy-Based (*DEEN — Deep Energy Estimator Network*, esportata in ONNX e addestrata su dataset HDF5 generati in MATLAB/Python) come termine di reward/regolarizzazione. Tale componente è stata successivamente **rimossa dalla pipeline RL finale** a favore di una funzione di reward analitica più stabile, interpretabile ed efficiente in fase di simulazione.

---

## Requisiti Software

**MATLAB / Simulink (pipeline attuale):**
- Simulink & Simulink Control Design
- Aerospace Blockset
- Deep Learning Toolbox
- Reinforcement Learning Toolbox
- UAV Toolbox
- Optimization Toolbox (`quadprog` per Minimum Snap)
- Parallel Computing Toolbox *(opzionale, per training parallelo)*

*(Solo per la pipeline legacy DEEN non più utilizzata nel training attuale: Deep Learning Toolbox Converter for ONNX Model Format; Python con `onnx`, `onnxruntime`, `h5py`, `numpy`.)*

---

# Teoria

## Path Planning Globale

### Tipologie di algoritmi

L'obiettivo del path planning è identificare un percorso ottimo o sub-ottimo da un punto di partenza a un punto di arrivo, minimizzando un costo (distanza o tempo operativo) e garantendo l'assenza di collisioni con gli ostacoli.

In generale si distinguono tre famiglie principali:
- **Graph search-based** (es. Dijkstra, A\*): deterministici e ottimali su griglia/grafo, ma computazionalmente onerosi su mappe 3D estese e ad alta risoluzione.
- **Basati su intelligenza artificiale / meta-euristiche** (es. algoritmi genetici, Ant Colony Optimization): iterativi e flessibili, ma spesso caratterizzati da tempi di convergenza elevati.
- **Sampling-based** (es. PRM, RRT, RRT\*): probabilistici, campionano lo spazio delle configurazioni per costruire progressivamente un albero o grafo di stati liberi da collisioni. Scalano bene in 3D e gestiscono agevolmente vincoli cinematici o anolonomi (*non-holonomic constraints*).

### RRT e RRT\*

L'algoritmo **RRT** (*Rapidly-exploring Random Tree*) inizializza l'albero dal nodo radice $q_{\text{start}}$, campiona un punto $q_{\text{rand}}$ nello spazio libero, trova il nodo più vicino $q_{\text{near}}$ nell'albero ed espande verso $q_{\text{rand}}$ con passo $\Delta q$ generando $q_{\text{new}}$. Se il segmento $(q_{\text{near}}, q_{\text{new}})$ è privo di collisioni, il nodo viene aggiunto all'albero. La ricerca termina quando un nodo entra entro una tolleranza $r_{\text{goal}}$ attorno a $q_{\text{goal}}$, e il percorso viene ricostruito a ritroso (*backtracking*).

```text
RRT* algorithm (schema di base)
    Input: q_start, q_goal, numero massimo iterazioni K, passo Δq, raggio rewiring r_rewire
    Output: Albero di ricerca T

    T.init(q_start)
    for k = 1 to K do
        q_rand ← SAMPLE()
        q_near ← NEAREST_VERTEX(T, q_rand)
        q_new  ← STEER(q_near, q_rand, Δq)
        if COLLISION_FREE(q_near, q_new) then
            Q_near ← NEAR_VERTICES(T, q_new, r_rewire)
            q_parent ← CHOOSE_BEST_PARENT(Q_near, q_near, q_new)
            T.add_vertex(q_new)
            T.add_edge(q_parent, q_new)
            if DIST(q_new, q_goal) < goal_tol then
                break
    return EXTRACT_PATH(T, q_goal)
```

Il RRT standard presenta però tre limiti noti:
1. È un algoritmo **non informato**, quindi esplora in modo uniforme anche lontano dal goal.
2. Il campionamento casuale può introdurre **nodi ridondanti** e percorsi a zig-zag più lunghi del necessario.
3. Il percorso prodotto è una **spezzata continua solo in posizione ($C^0$)**, non derivabile nei vertici e inadatta al tracciamento diretto da parte di un quadricottero ad alta velocità.

### Migliorie teoriche e scelte implementative

La letteratura di riferimento (*Teng & Wang, 2024*) propone di mitigare i limiti del RRT tramite:
1. **Campionamento dinamico** per ridurre la sovrapposizione di regioni già esplorate.
2. **Artificial Potential Field (APF)** per orientare l'espansione verso il goal e lontano dagli ostacoli:
   $$r = p_r \cdot r_r + p_{\text{blank}} \cdot r_{\text{blank}} + p_{\text{obs}} \cdot r_{\text{obs}} + p_{\text{goal}} \cdot r_{\text{goal}}$$
3. **Pruning dei nodi ridondanti** (*Line-of-Sight*), eventualmente con inserimento di nodi di margine se un segmento si avvicina troppo a un ostacolo.
4. **Ottimizzazione Minimum Snap** tramite spline polinomiali per rendere la traiettoria liscia e dinamicamente fattibile.

![Sovrapposizione delle regioni di ricerca nel RRT](imgs/rrt_overlap.png)

![Espansione guidata da APF nel RRT](imgs/rrt_apf_expansion.png)

![Ottimizzazione del percorso tramite pruning - fase 1](imgs/rrt_path_opt_1.png)

![Ottimizzazione del percorso tramite pruning - fase 2](imgs/rrt_path_opt_2.png)

**Implementazione effettiva nel progetto (`Path_planning_globale/`):**
- **APF-RRT\* (`run_apf_rrt_star.m`)**:
  - Campionamento sferico locale attorno all'ultimo nodo aggiunto (raggio $r_{\text{create}} = 800\text{ m}$); se il punto campionato collide con un edificio o esce dalla mappa, viene applicato un **goal bias** impostando $q_{\text{rand}} = q_{\text{goal}}$.
  - Espansione (*steering*) guidata da APF con passo $\rho = 50\text{ m}$, attrazione verso il goal ($k_{\text{att}} = 1.5$) e repulsione dagli edifici entro $1.2 \cdot v_r$ ($k_{\text{rep}} = 1.5$):
    $$q_{\text{new}} = q_{\text{near}} + \rho \left(\hat{d}_{\text{rand}} + k_{\text{att}}\,\hat{d}_{\text{goal}}\right) + \vec{F}_{\text{rep}}$$
  - Scelta del genitore ottimo a costo minimo (*rewiring* RRT\*) entro il raggio $r_{\text{rewire}} = 150\text{ m}$, con controllo collisioni lungo il segmento a risoluzione $\text{step\_size} = 5.0\text{ m}$ e margine di sicurezza dagli edifici (`margin = 10.0 m` di default).
  - Terminazione quando $\|q_{\text{new}} - q_{\text{goal}}\|_2 < 55\text{ m}$ (`goal_tol`), con numero massimo di iterazioni `numNodes = 30000`.
- **Line-of-Sight Pruning (`prune_path_los.m`)**: approccio *greedy* che, partendo dal waypoint corrente $X_i$, cerca il waypoint più lontano $X_j$ (procedendo a ritroso dall'ultimo nodo) collegabile con un segmento privo di collisioni (rispettando `margin = 10.0 m`). Non aggiunge nodi intermedi extra perché la distanza di sicurezza è già garantita dal `collisionChecking` con margine.

### Ottimizzazione Minimum Snap

La traiettoria è modellata come una funzione polinomiale a tratti di grado $n = 7$ su ciascuno dei tre assi $x, y, z$, definita su $N$ segmenti con tempi relativi $t \in [0, \Delta t_i]$:

$$p_i(t) = \sum_{k=0}^{7} c_{i,k}\, t^k, \qquad i = 1, \dots, N$$

Lo **snap** è la derivata quarta della posizione $p^{(4)}(t)$ (derivata terza della velocità, seconda dell'accelerazione, prima del jerk). Il metodo Minimum Snap minimizza l'integrale dello snap al quadrato lungo l'intera traiettoria, che corrisponde a minimizzare la variazione della spinta/controllo angolare del quadricottero:

$$\min_{\mathbf{c}} \; J = \sum_{i=1}^{N} \int_{0}^{\Delta t_i} \left(p_i^{(4)}(t)\right)^2 \mathrm{d}t = \mathbf{c}^\top \mathbf{Q}\, \mathbf{c}$$

**Implementazione effettiva (`MinimumSnapCorridors_3D.m`):**
- I waypoint risultanti dal pruning vengono prima **densificati** interpolando linearmente ogni `step = 30.0 m`, in modo da mantenere la spline strettamente aderente ai segmenti sicuri senza deviazioni eccessive verso gli edifici.
- Il tempo di percorrenza di ogni segmento è stimato come $\Delta t_i = \max(\|p_{i+1} - p_i\|_2 / v_{\text{avg}}, 1.0\text{ s})$ con $v_{\text{avg}} = 15\text{ m/s}$.
- Il problema quadratico (QP) è risolto indipendentemente sui tre assi con `quadprog` (algoritmo `interior-point-convex`, regolarizzazione $+10^{-6}\mathbf{I}$ su $\mathbf{Q}$) imponendo vincoli di uguaglianza:
  - Posizione iniziale e finale esatte, con velocità, accelerazione e jerk nulli ($d \in \{0, 1, 2, 3\}$) a partenza e arrivo.
  - Passaggio esatto per tutti i waypoint intermedi densificati ($d = 0$).
  - Continuità delle derivate fino al 5° ordine ($d \in \{0, \dots, 5\}$) tra segmenti consecutivi.
  - *(Nota: il Safe Flight Corridor cubico di raggio `r = 5.0 m` è visualizzato a scopo grafico, ma non è imposto come vincolo di disuguaglianza nel QP: la sicurezza rispetto agli edifici è garantita dalla combinazione del margine di 10 m nel pruning e della densificazione a 30 m).*
- La traiettoria viene campionata a **10 Hz** (`t_res = 0.1 s`), da cui `estrai_timeseries.m` ricava le serie temporali `sim_pos_des`, `sim_vel_des` (differenze finite) e `sim_yaw_des` ($\operatorname{unwrap}(\operatorname{atan2}(v_y, v_x))$).

---

## Reinforcement Learning con Soft Actor-Critic (SAC)

La strategia di controllo locale adottata è **Soft Actor-Critic (SAC)** (*Haarnoja et al., 2018, 2019*), un algoritmo **off-policy** actor-critic basato sul framework di **Maximum Entropy Reinforcement Learning**.

Nel Q-learning classico si cerca la funzione azione-valore ottima $Q^*(s,a)$ che soddisfa l'equazione di Bellman:

$$Q^*(s,a) = \mathbb{E}_{s' \sim P}\left[r(s,a) + \gamma \max_{a'} Q^*(s',a')\right]$$

Nel Deep RL continuo, una rete neurale $Q_\phi(s,a)$ approssima $Q^*$ minimizzando il **Mean-Squared Bellman Error (MSBE)** su mini-batch campionati da un replay buffer $\mathcal{D}$:

$$L(\phi, \mathcal{D}) = \mathbb{E}_{(s,a,r,s',d) \sim \mathcal{D}}\left[\left(Q_\phi(s,a) - y(r, s', d)\right)^2\right]$$

dove il target $y(r, s', d)$ utilizza reti target aggiornate tramite media mobile esponenziale (*Polyak averaging*): $\phi_{\text{targ}} \leftarrow (1-\tau)\phi_{\text{targ}} + \tau\phi$.

Rispetto a metodi deterministici come DDPG o TD3, **SAC** introduce tre elementi chiave:
1. **Twin Q-Networks (Clipped Double-Q)**: vengono addestrati due critic indipendenti $Q_{\phi_1}, Q_{\phi_2}$ e le relative reti target; nel calcolo del target e nell'aggiornamento dell'actor si usa $\min_{i=1,2} Q_{\phi_i}$ per mitigare la sovrastima dei Q-value.
2. **Policy stocastica gaussiana senza actor target**: l'actor $\pi_\theta(a|s)$ emette media e deviazione standard di una distribuzione gaussiana (limitata nello spazio delle azioni); nel target di Bellman l'azione futura $\tilde{a}' \sim \pi_\theta(\cdot|s')$ è campionata dalla policy corrente.
3. **Regolarizzazione a massima entropia con temperatura automatica $\alpha$**: l'obiettivo massimizza congiuntamente il ritorno atteso e l'entropia della policy $\mathcal{H}(\pi(\cdot|s))$, favorendo un'esplorazione robusta e una migliore generalizzazione:
   $$y(r, s', d) = r + \gamma (1 - d)\left(\min_{i=1,2} Q_{\phi_{\text{targ},i}}(s', \tilde{a}') - \alpha \log \pi_\theta(\tilde{a}' | s')\right)$$
   Il parametro $\alpha$ (`EntropyWeight`) viene ottimizzato automaticamente tramite discesa del gradiente per mantenere l'entropia della policy attorno al valore target $\bar{\mathcal{H}} = -\dim(\mathcal{A}) = -3$.

![Pseudocodice dell'algoritmo SAC](imgs/sac_pseudocode.png)

---

# Pipeline e Architettura del Sistema

Il sistema separa nettamente la pianificazione globale (calcolata una sola volta per ogni scenario) dal ciclo chiuso di simulazione e controllo locale in Simulink (`SAC_RL_env.slx`), eseguito con passo di campionamento dell'agente $T_s = 0.1\text{ s}$ (10 Hz).

```mermaid
flowchart LR
    subgraph Offline["Path Planning Globale (Offline)"]
        Map["Mappa Urbana 3D\n(crea_citta.m)"] --> RRT["APF-RRT* + LoS Pruning\n(run_path_planning.m)"]
        RRT --> MS["Minimum Snap 7° grado\n(MinimumSnapCorridors_3D.m)"]
        MS --> TS["Traiettoria Desiderata\nsim_pos_des, sim_yaw_des"]
    end

    subgraph Online["Simulazione & RL Locale (Simulink - 10 Hz)"]
        TS --> Sum(("+"))
        Agent["Agente SAC\n(Actor MLP)"] -->|"Δp body ∈ [-7.5, 7.5]³ m"| B2W["bodyToWorld(yaw)"]
        B2W --> Sum
        Sum -->|"pos_ref + yaw_des"| UAV["UAV Subsystem\n(PID + Motor Mixing + 6-DoF)"]
        UAV -->|"UAVState (Xe, Ve, ωb, rpy)"| Obs["State & Rays Extractor\n+ Errors & Goal Vector"]
        DynObs["Edifici + Sfere Dinamiche\n+ Suolo (z = -0.5 m)"] --> Obs
        Obs -->|"Osservazioni (267 dim)"| Agent
        Obs --> Term["check_terminal_state\n(Collisione / Suolo / Dev. / Timeout / Goal)"]
        Term -->|"isdone, flags, dist_goal"| Rew["Reward_Calculation"]
        Obs -->|"lidar_no_ground, altitude_norm"| Rew
        Agent -->|"azioni"| Rew
        Rew -->|"Reward scalare"| Agent
        Term -->|"isdone"| Agent
    end
```

Esempio visivo della pipeline di generazione scenario (mappa urbana 3D da 1 km³ con 40 edifici, percorso `APF-RRT*` e traiettoria ottimizzata `Minimum Snap`):

![Esempio di generazione scenario: mappa urbana 3D, APF-RRT* e Minimum Snap](imgs/plots_example_scenario.jpg)

---

## Ambiente di Simulazione e Modello UAV

Il modello del quadricottero (`UAV Subsystem` in `SAC_RL_env.slx`, derivato dal modello tunato in `modello_new/QuadcopterModel_testTuning.slx`) riceve in ingresso lo stato dello step precedente (in retroazione tramite blocco `Memory`), la posizione e lo yaw desiderati, e le **azioni residue** dell'agente. È composto da tre macro-blocchi:

1. **Control System (Controllori PID a cascata)**:
   - *XY Control*: trasforma l'errore di posizione orizzontale $(X_{\text{des}} - X, Y_{\text{des}} - Y)$ in riferimenti desiderati di *Roll* e *Pitch* tramite due PID e proiezione rispetto allo yaw corrente.
   - *Altitude Control*: regola la spinta verticale (*Thrust*) a partire dall'errore su $Z$.
   - *Attitude Control*: tre PID indipendenti su *Roll*, *Pitch* e *Yaw* che generano i comandi di assetto.
2. **Propeller Speed & Force/Torque**:
   - Una *Motor Mixing Matrix* converte `[Thrust, Roll, Pitch, Yaw]` nelle velocità angolari desiderate delle 4 eliche (con saturazione fisica tramite `Propeller Speed Limiter`).
   - Dalle velocità angolari al quadrato, dalla geometria dei bracci ($R_1, \dots, R_4$) e dalle costanti di spinta ($k_p$) e coppia ($k_m$) vengono calcolati la spinta totale $F_z$ in body frame e il vettore momento $M_{xyz}$.
3. **Environment & Dinamica 6-DoF**:
   - Calcola forza di gravità $F_g$ e resistenza aerodinamica $F_{\text{drag}}$.
   - Il blocco Aerospace Blockset `6DOF (Quaternion)` integra le equazioni del moto a 6 gradi di libertà restituendo lo stato aggiornato: posizione $X_e$ (convertita da NED a ENU con $Z$ verso l'alto), velocità lineare $V_e$, velocità angolare $\omega_b$ e angoli di Eulero `rpy`.

![Architettura del sottosistema UAV](imgs/UAV_subsystem.png)

### Gestione degli episodi e Fast Restart

- Ogni **scenario** è una struct MATLAB contenente:
  - `map`: vertici `v` ($8 \times 3 \times n_{\text{collision}}$), numero edifici `n_collision`, limiti `x_max, y_max, z_max`, `q_start`, `q_goal`.
  - `sim_pos_des`, `sim_vel_des`, `sim_yaw_des`: serie temporali a 10 Hz (`sim_vel_des` è stata usata per il tuning del modello UAV ed è commentata durante il training RL).
  - `dynamic_obstacles`: array di ostacoli sferici definiti da posizione iniziale `p0`, velocità costante `v` e raggio `radius` (con `v = [0 0 0]` per ostacoli sferici statici). Gli ostacoli dinamici vengono generati (`genera_ostacoli_dinamici.m`) scegliendo un punto target nel tratto centrale (20%–80%) della traiettoria e impostando una partenza a 30 m di distanza con velocità calibrata per intersecare il drone al tempo di passaggio teorico.
- Per abilitare la modalità **Fast Restart** di Simulink senza ricompilazione tra episodi, `pad_scenarios` (in `genera_tutti_i_dataset.m`) uniforma tutti gli scenari di un dataset alla lunghezza massima `MAX_STEPS` (mantenendo il drone in hovering sul goal nella coda di padding) e porta sempre a `10` l'array `dynamic_obstacles` (riempiendo gli slot inutilizzati con sfere di raggio `0`).
- Durante il training, `localResetFcn` (`get_RL_env.m`) estrae gli scenari in ordine permutato casualmente senza ripetizione (esaurita la permutazione, ne genera una nuova) e inizializza il drone in `q_start` con velocità nulla e yaw iniziale allineato alla traiettoria.

---

## Spazio delle Azioni e delle Osservazioni

### Spazio delle Azioni (`numAct = 3`)

L'agente genera a 10 Hz un vettore continuo $\mathbf{a}_t = [\Delta x_b, \Delta y_b, \Delta z_b] \in [-7.5, +7.5]^3\text{ m}$ espresso nel **body frame** del drone (asse $X$ in avanti, $Y$ laterale, $Z$ verticale). Prima di essere sommato alla posizione desiderata `sim_pos_des`, viene ruotato nel **world frame** tramite lo yaw corrente $\psi$ (`bodyToWorld`):

$$\Delta \vec{p}_{\text{world}} = \begin{bmatrix} \cos\psi & -\sin\psi & 0 \\ \sin\psi & \cos\psi & 0 \\ 0 & 0 & 1 \end{bmatrix} \Delta \vec{p}_{\text{body}}$$

**Motivazione del limite a $\pm 7.5\text{ m}$ per asse**: dovendo schivare sfere con raggio fino a $5\text{ m}$ e considerando un ingombro fisico del drone di raggio $0.5\text{ m}$, lo scostamento minimo necessario è $5.5\text{ m}$. Aggiungendo un margine di $2\text{ m}$ per compensare il ritardo dinamico e la saturazione del loop PID XY, si ottiene un limite di $\pm 7.5\text{ m}$ per singola componente (facilitando schivate puramente laterali o verticali).

### Spazio delle Osservazioni (`numObs = 267`)

Il vettore di osservazione (`delays = 1`, senza frame stacking attivo nella configurazione finale) è composto da **267 feature scalari** (`256` raggi LiDAR + `8` variabili di stato + `3` componenti di errore di posizione):

| Indici | Segnale | Dim. | Descrizione e Normalizzazione |
| :--- | :--- | :---: | :--- |
| `1 : 256` | `lidar_scan` | 256 | Distanze normalizzate in $[0, 1]$ su range massimo `50 m` (include edifici, sfere e piano del terreno $z = -0.5\text{ m}$). `0` = collisione, `1` = spazio libero $\ge 50\text{ m}$. |
| `257 : 259` | `state_norm` | 3 | Velocità lineare del drone ruotata in body frame (`worldToBody`), normalizzata per $v_{\max} = 30\text{ m/s}$ e tagliata in $[-1, 1]$. |
| `260 : 262` | `errors_body` | 3 | Errore di inseguimento $(\vec{p}_{\text{des}} - \vec{p}_{\text{curr}})$ ruotato in body frame rispetto a `sim_yaw_des`, normalizzato per `max_deviazione_pos = 100 m` e tagliato in $[-1, 1]$. |
| `263 : 265` | `goal_vec_norm` | 3 | Vettore verso il goal in body frame normalizzato in modo liscio tramite $\tanh\left(\frac{(\vec{p}_{\text{goal}} - \vec{X}_e)_{\text{body}}}{50.0}\right) \in (-1, 1)^3$. |
| `266` | `d_min` | 1 | Minimo tra i 256 raggi calcolati **senza terreno** (`min(lidar_scan_no_ground)`), in $[0, 1]$. |
| `267` | `altitude_norm` | 1 | Minimo dei raggi nel **cono verticale verso il basso** entro $\sim 30^\circ$ ($d_z \le -0.866$), normalizzato in $[0, 1]$. |

Ogni componente dell'osservazione è direttamente accoppiata ai termini della funzione di reward: `lidar_scan` e `d_min` informano sulla penalità ostacoli, `altitude_norm` sulla penalità di vicinanza al suolo (evitando che pareti laterali vengano confuse con il terreno), `errors_body` è correlato alle azioni residue, e `state_norm` + `goal_vec_norm` forniscono feedback sul progresso verso il target.

### Algoritmo di Ray Tracing LiDAR (`estrai_lidar_scan` in `SAC_RL_env.slx`)

Il sensore simulato genera **256 raggi** uniformemente distribuiti su una sfera unitaria tramite **Sfera di Fibonacci** con range massimo $R_{\max} = 50\text{ m}$ (scelto perché a velocità di punta intorno a $20\text{ m/s}$ garantisce un tempo di reazione massimo di $50 / 20 = 2.5\text{ s}$).

```matlab
% 1. Generazione direzioni unitarie (Sfera di Fibonacci, num_rays = 256)
indices = 0:(num_rays - 1);
phi = pi * (3 - sqrt(5)); % Angolo aureo
z = 1 - (indices ./ (num_rays - 1)) .* 2;
raggio_xy = sqrt(1 - z.^2);
theta = phi .* indices;
dirs = [cos(theta) .* raggio_xy; sin(theta) .* raggio_xy; z];

lidar_scan = max_range * ones(1, num_rays); % max_range = 50.0 m

% 2. Intersezione con edifici (AABB - Slab Method con pre-filtro spaziale)
% Per ogni edificio entro +/- max_range:
%   t0 = (b_min - pos_drone) ./ (dirs + 1e-8)
%   t1 = (b_max - pos_drone) ./ (dirs + 1e-8)
%   t_enter = max(min(t0, t1), [], 1);  t_exit = min(max(t0, t1), [], 1);
%   hit se (t_enter <= t_exit) & (t_exit > 0) -> d_imp = max(t_enter, 0)

% 3. Intersezione con ostacoli sferici statici/dinamici: P(t) = p0 + v * t
% Per ogni sfera:
%   v_vec = centro_sfera - pos_drone;  proj = v_vec' * dirs;
%   dist_ort_sq = dot(v_vec, v_vec) - proj.^2;
%   hit se (proj > 0) & (dist_ort_sq <= r^2) -> d_imp = proj - sqrt(r^2 - dist_ort_sq)

% Salvataggio scansione PRIVA di terreno (usata per d_min e penalità ostacoli)
lidar_scan_no_ground = lidar_scan / max_range;

% 4. Intersezione con il piano del terreno (z = -0.5 m) per raggi con dz < 0
%   t_ground = (-0.5 - pos_drone(3)) ./ dirs(3, downward_rays)
%   aggiorna lidar_scan dove t_ground > 0 e t_ground < lidar_scan
lidar_scan = lidar_scan / max_range;

% 5. Altitudine libera verso il basso (cono <= ~30° dalla verticale)
cone_down = dirs(3, :) <= -0.866;
altitude_norm = min(1.0, max(0.0, min(lidar_scan(cone_down))));
```

---

## Architettura delle Reti Neurali e Iperparametri SAC

Definiti in `Reinforcement Learning/get_RL_agent.m`:

### Reti Critic (2 reti gemelle identiche $Q_{\phi_1}, Q_{\phi_2}$)
- **Ramo stato (Observation)**: `Input(267)` $\rightarrow$ `FC(128)` $\rightarrow$ `ReLU` $\rightarrow$ `FC(128)`
- **Ramo azione (Action)**: `Input(3)` $\rightarrow$ `FC(128)`
- **Ramo comune**: `Concat(256)` $\rightarrow$ `ReLU` $\rightarrow$ `FC(128)` $\rightarrow$ `ReLU` $\rightarrow$ `FC(1)` (Q-value)

### Rete Actor (Policy Gaussiana $\pi_\theta$)
- **Trunk condiviso**: `Input(267)` $\rightarrow$ `FC(128)` $\rightarrow$ `ReLU` $\rightarrow$ `FC(128)` $\rightarrow$ `ReLU`
- **Testa Media (`MeanFC`)**: `FC(3)` — **pesi inizializzati a rumore gaussiano piccolo** ($\sim \mathcal{N}(0, 10^{-3})$) e **bias inizializzati a `0`**, così che all'inizio del training la policy media produca azioni quasi nulle evitando divergenze immediate.
- **Testa Deviazione Standard (`StdFC`)**: `FC(3)` $\rightarrow$ `Softplus` — **bias inizializzati a `-1.0`**, portando la deviazione standard iniziale da $\operatorname{softplus}(0) \approx 0.69$ a $\operatorname{softplus}(-1.0) \approx 0.31$: questo genera in esplorazione iniziale deviazioni fluide di circa $\pm 2\text{ m}$ anziché oscillazioni violente fino a $\pm 7.5\text{ m}$.

### Tabella degli Iperparametri SAC

| Parametro | Valore | Note |
| :--- | :---: | :--- |
| Tempo di campionamento ($T_s$) | `0.1 s` | 10 Hz |
| Discount factor ($\gamma$) | `0.995` | Orizzonte lungo (episodi fino a ~1000+ step) |
| Target Smooth Factor ($\tau$) | `1e-3` | Ridotto da `5e-3` per maggiore stabilità |
| Experience Buffer Length | `1e6` | Transizioni salvate |
| Mini-Batch Size | `256` | — |
| Learning Rate Critic | `5e-4` | Adam, L2 Reg `1e-4`, Gradient Threshold `1` |
| Learning Rate Actor | `1e-4` | Adam, L2 Reg `1e-4`, Gradient Threshold `1` |
| Entropy Weight iniziale ($\alpha_0$) | `0.2` | Auto-tuned (Adam, `lr = 3e-4`, `TargetEntropy = -3`) |
| Max Episodi / Max Step | `5000` / `3000` | Valutazione e salvataggio ogni `100` episodi |

*(Nel repository è presente anche una configurazione sperimentale TD3 in `get_RL_agent_TD3.m` con layer Swish e rumore Ornstein-Uhlenbeck, non utilizzata per gli agenti finali).*

---

## Condizioni di Terminazione

Valutate ad ogni step dal blocco `check_terminal_state` (`SAC_RL_env.slx`, con *latching* dei flag al primo evento rilevato):

| Evento | Condizione | Esito |
| :--- | :--- | :---: |
| **Traguardo raggiunto** | $\|\vec{p}_{\text{curr}} - \vec{p}_{\text{goal}}\|_2 < \text{tolleranza\_goal}$ (`2.0 m` standard; `10.0 m` solo in training per `v5`) | **Successo** |
| **Collisione ostacolo** | $\min(\text{lidar\_scan}) \le \frac{r_{\text{drone}}}{R_{\max}} = \frac{0.5}{50} = 0.01$ | **Fallimento** |
| **Schianto a terra** | $z_{\text{curr}} < 0\text{ m}$ | **Fallimento** |
| **Deviazione eccessiva** | $\|\vec{p}_{\text{curr}} - \vec{p}_{\text{des}}\|_2 > 100\text{ m}$ (`max_deviazione_pos`) | **Fallimento** |
| **Timeout al goal** | Una volta che $\|\vec{p}_{\text{des}} - \vec{p}_{\text{goal}}\|_2 < 0.01\text{ m}$, se trascorrono più di `8.0 s` senza raggiungere il goal | **Fallimento** |

---

## Funzione di Reward

Implementata nel blocco `Reward_Calculation` di `SAC_RL_env.slx`. Distingue **reward terminali** (applicati esclusivamente allo step in cui `isdone == true`) e **reward densi per step**.

### Reward Terminali (`isdone == true`)

$$R_{\text{term}} = \begin{cases} +300 & \text{se traguardo raggiunto} \\ -300 & \text{se collisione, schianto a terra, deviazione eccessiva o timeout} \end{cases}$$

### Reward per Step (`isdone == false`)

$$R_t = r_{\text{act}} + \min\!\left(r_{\text{obs}},\, r_{\text{ground}}\right) + r_{\text{prog}}$$

dove:

1. **Penalità sulle azioni** (incentiva azioni nulle quando non necessario deviare):
   $$r_{\text{act}} = -w_{\text{act}} \left(\frac{\|\mathbf{a}_t\|_2}{7.5\sqrt{3}}\right)^2, \qquad w_{\text{act}} = 1$$

2. **Penalità di vicinanza agli ostacoli (escluso il terreno)**, calcolata su `lidar_scan_no_ground` con soglia $d_{\text{safe}} = 0.5$ (ovvero $25\text{ m}$, metà del range LiDAR):
   $$r_{\text{obs}} = \begin{cases} -w_{\text{obs}} \left(\dfrac{d_{\text{safe}} - d_{\min}}{d_{\text{safe}}}\right)^2 & \text{se } d_{\min} < d_{\text{safe}} \\ 0 & \text{altrimenti} \end{cases}, \qquad w_{\text{obs}} = 5$$

3. **Penalità di vicinanza al suolo**, separata dagli ostacoli con peso inferiore e attiva solo sotto i $3\text{ m}$ ($d_{\text{ground}} = 3 / 50 = 0.06$):
   $$r_{\text{ground}} = -w_{\text{ground}} \left(\max\!\left(0,\, \frac{d_{\text{ground}} - \text{altitude\_norm}}{d_{\text{ground}}}\right)\right)^2, \qquad w_{\text{ground}} = 2$$
   I due contributi di sicurezza vengono combinati con `min(r_obs, r_ground)` (prendendo la penalità più severa, evitando la doppia penalizzazione simultanea).

4. **Reward di progresso verso il goal** (proporzionale all'avvicinamento compiuto nello step, non negativo):
   $$r_{\text{prog}} = w_{\text{prog}} \cdot \max\!\left(0,\, d_{\text{goal}, t-1} - d_{\text{goal}, t}\right), \qquad w_{\text{prog}} = 5$$

---

# Training, Scenari ed Evoluzione Sperimentale

## Protocollo di Training e Validazione

Il training viene eseguito per un massimo di 5000 episodi e interrotto manualmente quando le metriche di validazione si stabilizzano o mostrano segni di overfitting.
- Ogni **100 episodi**, `evaluationFcn.m` esegue una valutazione deterministica (`UseExplorationPolicy = false`) su **8 episodi di validazione** (con seed fissi `10, 20, ..., 80`), usando la **mediana** dei reward cumulativi come statistica di validazione (`rlCustomEvaluator_fun`) e salvando il checkpoint (`saved_agent`).
- Per il testing finale vengono selezionati i checkpoint con statistica di validazione più alta e coerente con l'andamento del training.

## Dataset di Scenari

Generati tramite `genera_tutti_i_dataset.m` e `crea_scenari_grezzi.m` (salvati in `Reinforcement Learning/Datasets/`):

| Livello | Dimensione mappa ($X \times Y \times Z$) | Edifici | Ostacoli sferici | Raggio sfere | Composizione Set (Train / Val / Test) | Ruolo |
| :--- | :---: | :---: | :--- | :---: | :---: | :--- |
| **L1** (`lv1mod`) | $800 \times 800 \times 800\text{ m}$ | 5 | 1 statico | $2\text{--}5\text{ m}$ | 80 / 20 / 20 | Training principale + Testing |
| **L1\_mod2** | $800 \times 800 \times 800\text{ m}$ | 10 | 1 statico (80% discesa, 20% salita) | $2\text{--}5\text{ m}$ | 100 / 20 / 20 | Training mirato all'atterraggio (`v6_lv1mod2`) |
| **L1\_ground** | $800 \times 800 \times 50\text{ m}$ | 5 | 1 statico (bassa quota) | $2\text{--}5\text{ m}$ | 20 (test) | Stress-test rilevazione suolo |
| **L2** | $1000 \times 1000 \times 1000\text{ m}$ | 40 | 0 (solo edifici) | — | 200 / 25 / 25 | Testing (verifica path globale) |
| **L3** | $1000 \times 1000 \times 1000\text{ m}$ | 5 | 5 dinamici | $2\text{--}5\text{ m}$ | 200 / 25 / 25 | Testing generalizzazione ostacoli dinamici |
| **L4** | $2000 \times 2000 \times 1000\text{ m}$ | 50 | 10 misti (statici/dinamici casuali) | $2\text{--}5\text{ m}$ | 200 / 25 / 25 | Testing integrato ad alta complessità |

**Perché il training è stato svolto solo su L1 / L1\_mod2**: nonostante la semplicità degli scenari L1 (singola sfera statica), gli agenti addestrati generalizzano molto efficacemente sia a città molto più dense (L2, L4 — dove il grosso della navigazione attorno agli edifici è svolto dal path planning globale) sia a gruppi multipli di ostacoli dinamici (L3, L4), riducendo drasticamente i tempi di addestramento.

---

## Problematiche Incontrate ed Evoluzione Iterativa degli Agenti

### 1. Dimensionamento fisico (Range LiDAR e Limite Azioni)
Nelle prime iterazioni (`v1`, `v2`), un range LiDAR di `20 m` si è rivelato insufficiente per schivare ostacoli a velocità fino a `20 m/s`. L'aumento del range a `50 m` (tempo di reazione fino a $2.5\text{ s}$) e l'estensione del limite azioni a $\pm 7.5\text{ m}$ per componente hanno reso il problema fisicamente risolvibile.

### 2. Conflitto tra evitamento ostacoli e atterraggio (Ground Conflict)
Stabiliti i parametri fisici, è emersa la principale criticità del sistema: **quando il terreno è incluso nei raggi LiDAR, l'agente tende a percepirlo come un ostacolo durante la fase di discesa verso un goal a bassa quota**, rallentando, oscillando in hovering fino al timeout o deviando dal target.

### 3. Cronologia delle versioni (Ablation / Iterazioni)

| Versione | Modifiche principali rispetto alla versione precedente |
| :--- | :--- |
| **`v1` – `v2`** *(non funzionanti)* | Primi test con LiDAR a 20 m; identificato il problema dei timeout al goal e la distanza di rilevamento insufficiente. |
| **`v3`** (`lv1mod`) | LiDAR aumentato a `50 m`; azioni a $\pm 7.5\text{ m}$; sostituzione distanza goal scalare con `goal_vec_norm` (3D); aggiunta `d_min`; timer di timeout al goal; inizializzazione controllata dei pesi dell'actor. |
| **`v4`** (`lv1mod`) | Separazione flag di `timeout` da `deviazione eccessiva`; separazione della penalità del suolo (attiva sotto `15 m`) da quella degli ostacoli; velocità portata in body frame; tuning parametri SAC per maggiore stabilità. |
| **`v5a`** *(non funz.)* | Introduzione dell'osservazione dedicata `altitude_norm` (cono inferiore a 30°). |
| **`v5`** (`lv1mod`) | Training con `tolleranza_goal = 10 m` e penalità del suolo ridotta per disaccoppiare completamente la schivata dall'atterraggio; testato con `tolleranza_goal = 2 m` e **senza rilevazione del terreno nel LiDAR**. |
| **`v6` (`lv1mod`)** | Ripristino `tolleranza_goal = 2 m` anche in training; soglia penalità suolo ridotta da `15 m` a `3 m`. Salvati checkpoint `v6a` (ep. 1600) e `v6b` (ep. 1100). |
| **`v6` (`lv1mod2`)** | Stessa architettura di `v6` ma addestrato su `train_scenarios_L1_mod2` (100 scenari, 10 edifici, **80% traiettorie in discesa**) per forzare l'apprendimento dell'atterraggio con rilevazione del suolo attiva. Salvati checkpoint `v6a` (ep. 2700) e `v6b` (ep. 3400, più consistente negli episodi adiacenti). |

### 4. Le due soluzioni ottime individuate

Per gestire il conflitto con il suolo sono emerse due strategie distinte, che identificano i **due agenti migliori del progetto**:

- **Miglior agente SENZA rilevazione del terreno nel LiDAR — `saved_agent_v5_lv1mod_v1` (`v5`)**:
  - Addestrato con `tolleranza_goal = 10 m` e valutato con `tolleranza_goal = 2 m` escludendo il piano del terreno dal LiDAR.
  - Ottiene le **migliori prestazioni complessive in tutti gli scenari** (90% L1, 92% L3, 84% L4, 100% L1\_ground). La semplificazione del compito consente una policy pulita e molto stabile nella generalizzazione sugli ostacoli dinamici; è un compromesso realistico poiché il path planning globale seleziona già punti di start/goal sicuri (e in alternativa si potrebbero azzerare le azioni residue in prossimità del goal).
  - *Limite*: se riattivata la rilevazione del terreno nel LiDAR, soffre nuovamente di timeout al goal (65% su L1 con 25% di timeout).

- **Miglior agente CON rilevazione del terreno nel LiDAR — `saved_agent_v6b_lv1mod2_v1` (`v6b_l1mod2`, checkpoint ep. 3400)**:
  - Addestrato sul dataset bilanciato verso la discesa `train_scenarios_L1_mod2` (80% discesa, 20% salita) con `tolleranza_goal = 2 m`, `altitude_norm` e penalità suolo attiva sotto i `3 m`.
  - È in grado di **evitare attivamente il terreno mantenendo 0% di schianti a terra** su tutti i test (85% L1, 88% L3, 72% L4, con appena 0%–4% di collisioni su L3 e L4).
  - *Limite*: prestazioni leggermente inferiori a `v5` su L4 (dove compaiono più deviazioni "Fuori Rotta", 20%), poiché il training prolungato per risolvere i timeout rende la policy leggermente più reattiva/instabile in presenza di molti ostacoli.

### 5. Discussione critica: esclusione vs. rilevazione del terreno nel LiDAR

La scelta adottata in `v5` di escludere il piano del terreno dalla scansione LiDAR passata all'agente RL **non è una semplificazione arbitraria**, ma riflette una prassi consolidata nei sistemi reali di navigazione autonoma per UAV, a patto di esplicitarne ipotesi e limiti:

- **Giustificazione tecnica e coerenza con la letteratura**:
  1. *Ground Plane Removal nelle pipeline LiDAR 3D*: nei sistemi reali basati su LiDAR 3D, il primo stadio di pre-processing consiste proprio nella **segmentazione e rimozione dei punti del suolo** (es. tramite *RANSAC plane fitting*, filtri di quota o metodi regionali come **Patchwork**, *Lim et al., 2021*, e **Patchwork++**, *Lee et al., 2022*), così che il modulo di obstacle avoidance riceva soltanto ostacoli *non-ground* (edifici, alberi, ostacoli dinamici) ed eviti falsi positivi continui generati dal terreno.
  2. *Separazione delle fasi di volo (Flight-Phase FSM)*: nei flight stack reali, la navigazione in crociera con evitamento ostacoli è disaccoppiata dalle fasi di decollo e atterraggio tramite una macchina a stati finiti; durante decollo/atterraggio l'evitamento ostacoli viene disattivato o attenuato e la quota è gestita da sensori dedicati (barometro, GNSS/RTK, rangefinder ToF/ultrasuoni rivolto verso il basso). Analogamente, molti lavori di DRL per UAV in letteratura addestrano la policy esclusivamente per la fase di crociera, affidando la protezione dal suolo a vincoli di quota minima (*geofencing*) o *safety layer* deterministici.
  3. *Garanzie della nostra architettura gerarchica*: il path planning globale (`APF-RRT*` + `Minimum Snap`) genera traiettorie di riferimento già libere dal terreno ($z \ge 1\text{ m}$), l'agente RL applica solo residui locali limitati ($\pm 7.5\text{ m}$), e la simulazione mantiene comunque attivo il controllo di schianto a terra (`z < 0`).
- **Limiti da dichiarare esplicitamente**:
  1. *Ipotesi di suolo piano e noto*: l'esclusione del terreno dal LiDAR presuppone un piano $z = 0$ noto a priori; su terreni irregolari, collinari o con dislivelli non mappati, un agente privo di percezione del terreno richiederebbe comunque un altimetro locale o una mappa di elevazione.
  2. *Schivate verso il basso a bassissima quota*: se un ostacolo impone una deviazione verso il basso ($\Delta z < 0$) quando il drone vola a $z < 7.5\text{ m}$, un agente cieco al terreno può avvicinarsi pericolosamente al suolo, a meno di introdurre un **safety clamp / geofence** deterministico ($z_{\text{ref}} = \max(z_{\text{des}} + \Delta z,\, z_{\min})$) o di usare una policy consapevole del terreno come `v6b_lv1mod2`.

---

# Risultati Sperimentali

I test sono stati eseguiti tramite `Reinforcement Learning/report_agent.m` in modalità deterministica (`MaxSteps = 5500`). I report completi, i grafici a torta e le traiettorie 3D di ogni episodio sono salvati in `reports agenti/`, mentre le curve di apprendimento sono in `versioni_agenti/`.

## Confronto Diretto: Miglior Agente senza Suolo (`v5`) vs. con Suolo (`v6b_lv1mod2`)

| Scenario (N) | Metrica | `v5_lv1mod` *(LiDAR senza suolo)* | `v6b_lv1mod2` *(LiDAR con suolo)* | Differenza (`v5` vs `v6b`) |
| :--- | :--- | :---: | :---: | :---: |
| **L1** (20) | Successi / Coll. / Schianti / Fuori Rotta / Timeout | **90.0%** / 5% / 0% / 0% / 5% | **85.0%** / 5% / 0% / 0% / 10% | **+5.0 pp** successi (`v5`) |
| **L3** (25) | Successi / Coll. / Schianti / Fuori Rotta / Timeout | **92.0%** / 4% / 0% / 0% / 4% | **88.0%** / **0%** / 0% / 8% / 4% | **+4.0 pp** successi (`v5`), ma `v6b` ha **0% collisioni** |
| **L4** (25) | Successi / Coll. / Schianti / Fuori Rotta / Timeout | **84.0%** / 12% / 0% / 0% / 4% | **72.0%** / **4%** / 0% / 20% / 4% | **+12.0 pp** successi (`v5`); `v6b` meno collisioni ma più *Fuori Rotta* |

Dal confronto emergono due profili complementari:
- **`v5_lv1mod`** garantisce il più alto tasso di completamento missione su tutti i livelli (+4% ÷ +12%) e zero episodi *Fuori Rotta*, confermando la maggiore regolarità della policy quando il problema è disaccoppiato dalla rilevazione del suolo.
- **`v6b_lv1mod2`** dimostra che è possibile integrare la percezione del suolo direttamente nel LiDAR senza subire alcuno schianto a terra (0%) e riducendo addirittura le collisioni sugli scenari dinamici (0% su L3, 4% su L4), al prezzo di manovre evasive più conservative che talvolta portano a superare la soglia di deviazione massima su L4 (20% *Fuori Rotta*).

## Tabella Comparativa Completa di Tutte le Versioni Testate

| Agente | Configurazione Test | Dataset (N) | Successi | Collisioni | Schianti Terra | Fuori Rotta | Timeout | Incompleti |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `v3_lv1mod` | LiDAR con suolo | L1 (20) | 13 (**65.0%**) | 1 (5.0%) | 0 (0.0%) | 5 (25.0%) | 1 (5.0%) | 0 (0.0%) |
| `v3_lv1mod` | LiDAR con suolo | L3 (25) | 16 (**64.0%**) | 8 (32.0%) | 0 (0.0%) | 1 (4.0%) | 0 (0.0%) | 0 (0.0%) |
| `v3_lv1mod` | LiDAR senza suolo | L1 (20) | 18 (**90.0%**) | 1 (5.0%) | 0 (0.0%) | 0 (0.0%) | 1 (5.0%) | 0 (0.0%) |
| `v3_lv1mod` | LiDAR senza suolo | L3 (25) | 17 (**68.0%**) | 8 (32.0%) | 0 (0.0%) | 0 (0.0%) | 0 (0.0%) | 0 (0.0%) |
| `v4_lv1mod` | LiDAR con suolo | L1 (20) | 12 (**60.0%**) | 1 (5.0%) | 2 (10.0%) | 2 (10.0%) | 3 (15.0%) | 0 (0.0%) |
| `v4_lv1mod` | LiDAR con suolo | L3 (25) | 15 (**60.0%**) | 5 (20.0%) | 0 (0.0%) | 5 (20.0%) | 0 (0.0%) | 0 (0.0%) |
| **`v5_lv1mod`** *(Best no-ground)* | **LiDAR senza suolo** | **L1\_ground (20)** | **20 (100.0%)** | 0 (0.0%) | 0 (0.0%) | 0 (0.0%) | 0 (0.0%) | 0 (0.0%) |
| **`v5_lv1mod`** *(Best no-ground)* | **LiDAR senza suolo** | **L1 (20)** | **18 (90.0%)** | 1 (5.0%) | 0 (0.0%) | 0 (0.0%) | 1 (5.0%) | 0 (0.0%) |
| **`v5_lv1mod`** *(Best no-ground)* | **LiDAR senza suolo** | **L3 (25)** | **23 (92.0%)** | 1 (4.0%) | 0 (0.0%) | 0 (0.0%) | 1 (4.0%) | 0 (0.0%) |
| **`v5_lv1mod`** *(Best no-ground)* | **LiDAR senza suolo** | **L4 (25)** | **21 (84.0%)** | 3 (12.0%) | 0 (0.0%) | 0 (0.0%) | 1 (4.0%) | 0 (0.0%) |
| `v5_lv1mod` | LiDAR con suolo *(ablation)* | L1 (20) | 13 (**65.0%**) | 1 (5.0%) | 0 (0.0%) | 0 (0.0%) | 5 (25.0%) | 1 (5.0%) |
| `v6a_lv1mod` *(ep. 1600)* | LiDAR con suolo | L1 (20) | 14 (**70.0%**) | 1 (5.0%) | 2 (10.0%) | 0 (0.0%) | 3 (15.0%) | 0 (0.0%) |
| `v6a_lv1mod` *(ep. 1600)* | LiDAR con suolo | L3 (25) | 19 (**76.0%**) | 5 (20.0%) | 0 (0.0%) | 0 (0.0%) | 1 (4.0%) | 0 (0.0%) |
| `v6a_lv1mod` *(ep. 1600)* | LiDAR senza suolo | L1 / L3 / L4 | 85% / 76% / 52% | 5% / 20% / 40% | 5% / 0% / 0% | 0% / 0% / 4% | 5% / 4% / 4% | 0% |
| `v6b_lv1mod` *(ep. 1100)* | LiDAR con suolo | L1 (20) | 16 (**80.0%**) | 1 (5.0%) | 2 (10.0%) | 0 (0.0%) | 1 (5.0%) | 0 (0.0%) |
| `v6b_lv1mod` *(ep. 1100)* | LiDAR con suolo | L3 (25) | 11 (**44.0%**) | 13 (52.0%) | 0 (0.0%) | 0 (0.0%) | 1 (4.0%) | 0 (0.0%) |
| `v6a_lv1mod2` *(ep. 2700)* | LiDAR con suolo | L1 (20) | 17 (**85.0%**) | 0 (0.0%) | 0 (0.0%) | 0 (0.0%) | 3 (15.0%) | 0 (0.0%) |
| `v6a_lv1mod2` *(ep. 2700)* | LiDAR con suolo | L2 (25) | 21 (**84.0%**) | 0 (0.0%) | 0 (0.0%) | 2 (8.0%) | 2 (8.0%) | 0 (0.0%) |
| `v6a_lv1mod2` *(ep. 2700)* | LiDAR con suolo | L4 (25) | 15 (**60.0%**) | 7 (28.0%) | 0 (0.0%) | 2 (8.0%) | 1 (4.0%) | 0 (0.0%) |
| **`v6b_lv1mod2`** *(Best ground, ep. 3400)* | **LiDAR con suolo** | **L1 (20)** | **17 (85.0%)** | 1 (5.0%) | **0 (0.0%)** | 0 (0.0%) | 2 (10.0%) | 0 (0.0%) |
| **`v6b_lv1mod2`** *(Best ground, ep. 3400)* | **LiDAR con suolo** | **L3 (25)** | **22 (88.0%)** | **0 (0.0%)** | **0 (0.0%)** | 2 (8.0%) | 1 (4.0%) | 0 (0.0%) |
| **`v6b_lv1mod2`** *(Best ground, ep. 3400)* | **LiDAR con suolo** | **L4 (25)** | **18 (72.0%)** | **1 (4.0%)** | **0 (0.0%)** | 5 (20.0%) | 1 (4.0%) | 0 (0.0%) |

*(Nota: nella cartella `reports agenti/saved_agent_v6b_lv1mod2_v1/test_scenarios_lv2/` il file di riepilogo interno `saved_agent_v6b_lv1mod2_v1_test_scenarios_L3_Riassunto.txt` corrisponde al test su `test_scenarios_L3.mat`, correttamente riportato in tabella come L3).*

---

## Benchmarking secondo lo Stato dell'Arte (`v5` vs `v6b_lv1mod2`)

Per valutare in modo rigoroso gli agenti RL (`v5_lv1mod` senza rilevazione del suolo e `v6b_lv1mod2` con rilevazione del suolo) senza introdurre test ad hoc, si adotta il protocollo standard utilizzato nella letteratura su *UAV 3D Obstacle Avoidance* (*FlightBench*, *ICRA DodgeDrone*, *Meng et al., 2025*):

### 1. Scenari di Valutazione Standard (da Letteratura)
- **Ambienti statici / urbani a densità crescente** (*FlightBench* — Forest/Maze, *Lei et al., 2025*): `bench_urban_manhattan.mat` (griglia canyon urbana, `z_max = 120 m`, 30 scenari) e `bench_urban_dense.mat` (città random densa fino a 150 edifici, `z_max = 120 m`, 30 scenari), oltre agli scenari storici `L1`, `L2`.
- **Ambienti con ostacoli dinamici ad alta velocità** (*Meng et al., 2025*, *ICRA DodgeDrone*): `bench_dynamic_fast_5.mat` (5 ostacoli dinamici `5–10 m/s`, 30 scenari) e `bench_dynamic_fast_10.mat` (10 ostacoli dinamici `5–10 m/s`, 30 scenari), oltre agli scenari storici `L3`, `L4`.
- *(Per l'analisi sul terreno esistono inoltre i dataset in `Datasets/test_rilevazione_terreno/`.)*

### 2. Baseline di Confronto Standard
- **Metodo reattivo classico — 3D Reactive APF** (*Khatib, 1986*; utilizzato come baseline non-DRL contro SAC in *Lei et al., 2025*): implementato in `APFReactiveAgent.m` sugli stessi 256 raggi LiDAR in `SAC_RL_env.slx` e valutato in **entrambe** le modalità (`APF_3D_no_ground` vs `SAC_v5_lv1mod`, `APF_3D_ground` vs `SAC_v6b_lv1mod2`).
- **Confronto tra algoritmi DRL** *(opzionale)*: **TD3** (già predisposto in `get_RL_agent_TD3.m`) o **PPO** sugli stessi scenari.

### 3. Metriche di Valutazione Standard
Calcolate sugli stessi episodi per tutti i modelli confrontati (in linea con *Lei et al., 2025* e *FlightBench*):
- **Sicurezza**: *Success Rate (SR %)*, *Collision Rate (CR %)*, *Ground Crash Rate (%)*, *Out-of-Route Rate (OR %)*, *Timeout Rate (TR %)* e **Minimum Clearance** geometrica dagli ostacoli ($d_{\min}$) e dal terreno ($z_{\min}$).
- **Efficienza della traiettoria**: **Path Length Ratio** ($L_{\text{actual}} / L_{\text{ref}}$) e **Flight Time** ($T_{\text{actual}}$, analogo ad *ATS* in *Lei et al., 2025*).
- **Qualità del moto e tempi di calcolo**: **Mean Jerk** ($\frac{1}{N}\sum \|\dddot{p}_k\|_2$ a 10 Hz, variante della smoothness basata sul jerk di *FlightBench*), **Control Effort** ($\|\Delta \vec{p}\|_2$ medio), **Tracking RMSE** e **Inference Time per step** (analogo ad *ASDT* in *Lei et al., 2025*).

### 4. Risultati del Benchmark Completo (`480` episodi, `0` errori runtime)

I risultati completi sono salvati in `reports agenti/benchmark_letteratura/` (`benchmark_episodes.csv`, `benchmark_summary.csv`, `benchmark_summary.md`).

#### Sintesi Aggregata sui 120 Scenari per Modello

| Modello | LiDAR Ground | SR (%) | Coll (%) | Ground (%) | Fuori Rotta (%) | Timeout (%) | $d_{\min}$ (m) | $L/L_{\text{ref}}$ | $T/T_{\text{ref}}$ | Jerk ($\text{m/s}^3$) | $\|\Delta p\|$ (m) | RMSE (m) | Inf (ms) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`SAC_v5_lv1mod`** | No | **61.7%** (74/120) | **18.3%** | 6.7% | **7.5%** | 5.8% | 2.11 | 1.091 | **1.021** | 208.4 | **2.71** | 16.26 | 5.25 |
| **`SAC_v6b_lv1mod2`** | Sì | **50.8%** (61/120) | 25.8% | 6.7% | 10.0% | 6.7% | **3.89** | 1.098 | 1.039 | 222.6 | 5.77 | 19.50 | 5.29 |
| **`APF_3D_no_ground`** | No | **45.8%** (55/120) | 34.2% | 7.5% | 7.5% | **5.0%** | 2.33 | **1.083** | 1.026 | **158.7** | 4.40 | **15.27** | **0.56** |
| **`APF_3D_ground`** | Sì | **34.2%** (41/120) | 37.5% | **5.0%** | 15.0% | 8.3% | 2.41 | 1.099 | 1.030 | 166.4 | 4.16 | 18.07 | 0.96 |

#### Tabella Dettagliata per Categoria Benchmark (`N = 30` ciascuna)

| Modello | Ground | Dataset | SR (%) | Coll (%) | Ground (%) | Fuori Rotta (%) | Timeout (%) | $d_{\min}$ (m) | $z_{\min}$ (m) | $L/L_{\text{ref}}$ | $T$ (s) | Jerk ($\text{m/s}^3$) | $\|\Delta p\|$ (m) | RMSE (m) | Inf (ms) |
| :--- | :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`SAC_v5_lv1mod`** | No | `bench_urban_manhattan` | **46.7** | **23.3** | 6.7 | 16.7 | 6.7 | 2.38 | 44.49 | 1.096 | 52.3 | 188.06 | **3.78** | 19.35 | 5.25 |
| **`SAC_v5_lv1mod`** | No | `bench_urban_dense` | **33.3** | **36.7** | 6.7 | **10.0** | 13.3 | 2.34 | 40.30 | **1.095** | 52.4 | 198.96 | **3.23** | **14.39** | 5.25 |
| **`SAC_v5_lv1mod`** | No | `bench_dynamic_fast_5` | **90.0** | **6.7** | 3.3 | **0.0** | **0.0** | 2.04 | 30.11 | 1.078 | 49.2 | 174.66 | **1.83** | 14.85 | 5.25 |
| **`SAC_v5_lv1mod`** | No | `bench_dynamic_fast_10` | 76.7 | **6.7** | 10.0 | 3.3 | 3.3 | 1.93 | 29.10 | 1.103 | 47.8 | 264.47 | **2.87** | 16.84 | 5.25 |
| `APF_3D_no_ground` | No | `bench_urban_manhattan` | 36.7 | 43.3 | 6.7 | **6.7** | 6.7 | 2.31 | 45.47 | 1.097 | 52.3 | 186.86 | 4.45 | **16.99** | **0.56** |
| `APF_3D_no_ground` | No | `bench_urban_dense` | 20.0 | 50.0 | **0.0** | 20.0 | **10.0** | 2.52 | 41.48 | 1.102 | 50.1 | 160.62 | 4.27 | 15.74 | **0.56** |
| `APF_3D_no_ground` | No | `bench_dynamic_fast_5` | 70.0 | 20.0 | 6.7 | **0.0** | 3.3 | 2.54 | 26.24 | **1.070** | 49.7 | **132.43** | 3.71 | **13.61** | **0.56** |
| `APF_3D_no_ground` | No | `bench_dynamic_fast_10` | 56.7 | 23.3 | 16.7 | 3.3 | **0.0** | 2.01 | 23.03 | 1.084 | 47.9 | **172.15** | 5.28 | **16.06** | **0.56** |
| **`SAC_v6b_lv1mod2`** | Sì | `bench_urban_manhattan` | 30.0 | 33.3 | 6.7 | 16.7 | 13.3 | **3.83** | 34.93 | 1.104 | 55.4 | 240.47 | 6.80 | 17.17 | 5.29 |
| **`SAC_v6b_lv1mod2`** | Sì | `bench_urban_dense` | 26.7 | 40.0 | 6.7 | 13.3 | 13.3 | **3.58** | 38.36 | 1.105 | 54.5 | 222.19 | 6.17 | 17.27 | 5.29 |
| **`SAC_v6b_lv1mod2`** | Sì | `bench_dynamic_fast_5` | 66.7 | 16.7 | 6.7 | 10.0 | **0.0** | **4.41** | 30.59 | 1.131 | 50.6 | 232.25 | 4.56 | 22.51 | 5.29 |
| **`SAC_v6b_lv1mod2`** | Sì | `bench_dynamic_fast_10` | **80.0** | 13.3 | 6.7 | **0.0** | **0.0** | **3.59** | 29.29 | **1.066** | 48.3 | 208.08 | 6.26 | 18.60 | 5.29 |
| `APF_3D_ground` | Sì | `bench_urban_manhattan` | 36.7 | 46.7 | **3.3** | **6.7** | 6.7 | 2.44 | 45.53 | 1.108 | 51.5 | 191.08 | 4.43 | 19.74 | 0.96 |
| `APF_3D_ground` | Sì | `bench_urban_dense` | 13.3 | 53.3 | **0.0** | 20.0 | 13.3 | 2.23 | 56.27 | 1.098 | 49.4 | **150.84** | 3.84 | 14.77 | 0.96 |
| `APF_3D_ground` | Sì | `bench_dynamic_fast_5` | 56.7 | 13.3 | **3.3** | 13.3 | 13.3 | 2.57 | 33.14 | 1.086 | 50.0 | 141.35 | 3.62 | 16.10 | 0.96 |
| `APF_3D_ground` | Sì | `bench_dynamic_fast_10` | 30.0 | 36.7 | 13.3 | 20.0 | **0.0** | 2.15 | 29.89 | 1.112 | 47.6 | 190.55 | 4.98 | 21.23 | 0.96 |

#### Analisi Critica dei Risultati

1. **Superiorità netta del SAC rispetto al 3D Reactive APF a parità di percezione**:
   - In configurazione *no-ground*, `SAC_v5_lv1mod` supera `APF_3D_no_ground` su **tutti e 4 i benchmark** (**+15.9 pp** medi: `61.7%` vs `45.8%`), quasi dimezzando le collisioni (`18.3%` vs `34.2%`) e riducendo sensibilmente lo sforzo di controllo (`2.71 m` vs `4.40 m`).
   - In configurazione *ground*, `SAC_v6b_lv1mod2` supera `APF_3D_ground` di **+16.6 pp** medi (`50.8%` vs `34.2%`), con un divario di **+50.0 pp** su `bench_dynamic_fast_10` (`80.0%` vs `30.0%`), dove il campo potenziale puro soffre tra collisioni (`36.7%`), fuori rotta (`20.0%`) e schianti (`13.3%`). Il vantaggio dell'approccio basato su SAC rispetto ad APF è coerente con quanto osservato in *Lei et al. (2025)* (`SAC-P` vs `APF`: `+8.1/+11.1 pp` su tre missioni con ostacoli statici a quota costante), amplificato qui dal regime 3D dinamico ad alta velocità (`5–10 m/s`).
2. **Validazione sperimentale simmetrica del conflitto col terreno**:
   - Includendo il piano del terreno grezzo nei raggi LiDAR, il tasso di successo cala in modo quasi identico sia in SAC (**`-10.9 pp`**: `61.7% → 50.8%`) sia in APF (**`-11.6 pp`**: `45.8% → 34.2%`). Ciò dimostra che il degrado è intrinseco alla percezione non filtrata del suolo e non un limite specifico dell'apprendimento RL, confermando la prassi di *ground plane removal* (*Patchwork* / *Patchwork++*).
3. **Trade-off quantitativo tra `SAC_v5` e `SAC_v6b` e limiti a bassa quota**:
   - `SAC_v5` eccelle in tasso di successo medio (`61.7%`), efficienza di controllo (`||Δp|| = 2.71 m`) e tempo di volo (`T/T_ref = 1.021`).
   - `SAC_v6b` garantisce una **clearance media dagli ostacoli quasi doppia (`3.89 m` vs `2.11 m`)** e ottiene il miglior risultato assoluto su `bench_dynamic_fast_10` (`80.0%` vs `76.7%`, con meno schianti a terra `6.7%` vs `10.0%`).
   - A quota urbana realistica (`z_max = 120 m`), entrambi gli agenti SAC registrano comunque un `6.7%` di `GroundCrash` (8/120 episodi) durante manovre evasive brusche, evidenziando l'utilità di integrare un *safety filter* deterministico in quota nei lavori futuri.
4. **Coerenza con *FlightBench* (*Yu et al., 2025*)**:
   - I modelli SAC mostrano **Jerk più elevato** (`208–223 m/s³`) rispetto all'APF analitico (`159–166 m/s³`), confermando il compromesso tra reattività e fluidità delle policy RL evidenziato in *FlightBench*.
   - Negli ambienti urbani confinati (`bench_urban_manhattan` e `bench_urban_dense`, con 71–150 edifici), tutti i modelli registrano un netto calo (`26.7%–46.7%` per SAC, in linea con il `30%–50%` dei metodi learning-based su *Maze* in *FlightBench*), dovuto al *distribution shift* rispetto al training su mappe sparse (`L1` / `L1_mod2`).
5. **Fattibilità real-time**: tutti i modelli operano ben al di sotto del budget temporale di `100 ms` (10 Hz): `0.56–0.96 ms/step` per APF e `5.25–5.29 ms/step` per SAC.

---

# Bibliografia di Riferimento

### Paper presenti nel repository (`Paper/`)
- **Haarnoja, T., Zhou, A., Abbeel, P., & Levine, S. (2018).** *Soft Actor-Critic: Off-Policy Maximum Entropy Deep Reinforcement Learning with a Stochastic Actor.* ICML 2018 (`haarnoja18b.pdf`).
- **Haarnoja, T., Zhou, A., Hartikainen, K., et al. (2019).** *Soft Actor-Critic Algorithms and Applications.* arXiv:1812.05905v2 (`1812.05905v2.pdf`).
- **Teng, C., & Wang, L. (2024).** *Path planning and trajectory optimization based on an improved RRT algorithm.* Preprint DOI: 10.21203/rs.3.rs-4320725/v1 (`v1_covered_13b47848-1f26-4bab-b368-f51e86bfbf7b.pdf`).
- **Meng, W., Zhang, X., Zhou, L., Guo, H., & Hu, X. (2025).** *Advances in UAV Path Planning: A Comprehensive Review of Methods, Challenges, and Future Directions.* Drones, 9(5), 376 (`drones-09-00376-v2.pdf`).
- **Boney, R., Kannala, J., & Ilin, A. (2019).** *Regularizing Model-Based Planning with Energy-Based Models.* CoRL 2019 (`boney20a.pdf`) — *riferimento storico per la fase DEEN*.
- **LeCun, Y., Chopra, S., Hadsell, R., Ranzato, M., & Huang, F. J. (2006).** *A Tutorial on Energy-Based Learning.* MIT Press (`lecun-06.pdf`) — *riferimento storico per la fase DEEN*.

### Riferimenti aggiuntivi su Ground Segmentation, Baseline APF e Benchmarking UAV (`Paper/`)
- **Khatib, O. (1986).** *Real-Time Obstacle Avoidance for Manipulators and Mobile Robots.* International Journal of Robotics Research, 5(1), 90–98.
- **Lei, B., Hu, W., Ren, Z., & Ji, S. (2025).** *DRL-Based UAV Autonomous Navigation and Obstacle Avoidance with LiDAR and Depth Camera Fusion.* Aerospace, 12(9), 848. DOI: `10.3390/aerospace12090848` (`aerospace-12-00848-v3.pdf`).
- **Jin, F., Ye, Z., Li, M., Xiao, H., Zeng, W., & Wen, L. (2025).** *A New Hybrid Reinforcement Learning with Artificial Potential Field Method for UAV Target Search.* Sensors, 25(9), 2796. DOI: `10.3390/s25092796` (`sensors-25-02796.pdf`).
- **Yu, S.-A., Yu, C., Gao, F., Wu, Y., & Wang, Y. (2025).** *FlightBench: Benchmarking Learning-based Methods for Ego-vision-based Quadrotors Navigation.* arXiv:2406.05687v3 (`2406.05687v3.pdf`).
- **Xu, B., Gao, F., Yu, C., Zhang, R., Wu, Y., & Wang, Y. (2024).** *OmniDrones: An Efficient and Flexible Platform for Reinforcement Learning in Drone Control.* IEEE Robotics and Automation Letters (RA-L), 9(3), 2838–2845. DOI: `10.1109/LRA.2024.3356168` (`OmniDrones_...pdf`).
- **Lim, H., Oh, M., & Myung, H. (2021).** *Patchwork: Concentric Zone-Based Region-Wise Ground Segmentation With Ground Likelihood Estimation Using a 3D LiDAR Sensor.* IEEE Robotics and Automation Letters (RA-L), 6(4), 6458–6465 (`2108.05560v2.pdf`).
- **Lee, S., Lim, H., & Myung, H. (2022).** *Patchwork++: Fast and Robust Ground Segmentation Solving Partial Under-Segmentation Using 3D Point Cloud.* IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS), pp. 13276–13283 (`2207.11919v2.pdf`).
