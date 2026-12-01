# Intelligent Emergency Route Planner & CAD (SIH 2024 – SIH1617)
### Dynamic Nearest Hospital Rationalization Across a 50 KM Real-World Metropolitan Region

---

## 📌 1. Project Overview & SIH Problem Statement
- **Hackathon / Course**: Smart India Hackathon (SIH 2024)
- **Problem Statement Code**: **SIH1617**
- **Theme**: *Dynamic route rationalization model based on machine learning/AI based on real-time traffic and road parameters.*
- **Coverage**: **50 KM Regional Medical Network** (Delhi NCR Metropolitan Corridor encompassing Central Delhi, Gurgaon, Noida, Greater Noida, Ghaziabad, and Faridabad).
- **Core Mission**: Emergency vehicles (ambulances, trauma response units) must dynamically identify the **fastest reachable emergency hospital** under unpredictable, changing road traffic, bottlenecks, and accidents, rather than relying on misleading straight-line distance.

---

## 🏥 2. Real Emergency Hospitals (50 KM Scope)

The system continuously tracks and evaluates **12 major emergency tertiary hospitals** across the 50 km zone:

| Hospital Name | Trauma Level | ICU Beds (Avail/Total) | Helipad | Primary Corridor |
| :--- | :---: | :---: | :---: | :--- |
| **Dr. RML Emergency Hospital** | Level 2 Critical Care | 11 / 60 | No | Central Delhi Hub |
| **Sir Ganga Ram Hospital** | Super Specialty & Cardiac | 14 / 80 | No | West Delhi Corridor |
| **AIIMS Apex Trauma Center** | Level 1 National Trauma | 24 / 140 | Yes | Ring Road South Corridor |
| **Safdarjung Emergency Hub** | Level 1 Trauma & Burns | 18 / 95 | No | Ring Road South Corridor |
| **Max Super Speciality Saket** | Level 1 Neuro & Cardiac | 16 / 75 | Yes | South Delhi Arterial |
| **Indraprastha Apollo Hospital** | Level 1 Comprehensive | 22 / 110 | Yes | Mathura Road / Sarita Vihar |
| **Fortis Memorial Research Institute** | Level 1 Trauma Hub | 15 / 85 | Yes | NH-48 / Gurgaon Sector 44 |
| **Medanta - The Medicity** | Level 1 Advanced Trauma | 38 / 200 | Yes | Sohna Road / Gurgaon |
| **Jaypee Hospital Trauma** | Expressway Emergency | 19 / 70 | Yes | Noida-Greater Noida Exp |
| **Yashoda Super Specialty** | Critical & Burn Care | 12 / 65 | No | Delhi-Meerut Expressway |
| **Sharda Regional Trauma Center** | Level 1 Regional Trauma | 29 / 90 | No | Pari Chowk / Gr. Noida |
| **Asian Institute of Medical Sciences** | Level 2 Cardiac & Trauma | 9 / 55 | No | Faridabad Sector Bypass |

---

## 🧮 3. Dynamic Nearest Hospital Rationalization Model

Standard GPS systems recommend hospitals based solely on straight-line geographic distance $d_{\text{straight}}$, which fails when high-speed expressways or severe traffic bottlenecks exist.

### Dynamic Arrival Time Formulation
For an incident at node $S$, the system evaluates every hospital $H_i$:
$$v_{\text{effective}}(e) = \max\left(8.0, \frac{v_{\text{base}}(e)}{C(e)} \cdot R(e)\right) \text{ km/h}$$
$$g(u, v) = \text{Travel Time}(e) = \frac{d(e)}{v_{\text{effective}}(e)} \times 60 \text{ minutes}$$
$$\text{ETA}(S, H_i) = \min_{\text{paths}} \sum_{e \in \text{path}} \text{Travel Time}(e)$$

### Mathematical Ranking
Hospitals are sorted dynamically by $\text{ETA}(S, H_i)$ in real time. If an incident occurs on NH-48 in Gurgaon, the system immediately prioritizes Fortis and Medanta (5–9 mins) over closer-in-km but traffic-jammed Central Delhi hospitals.

---

## 📊 4. Search Algorithms Comparison

| Metric | BFS (Hop Count) | DFS (Deep Crawl) | Greedy Best-First | A* Search (SIH1617) |
| :--- | :---: | :---: | :---: | :---: |
| **Optimality** | Suboptimal (hops only) | Worst (erratic) | Suboptimal | **Guaranteed Optimal** |
| **Traffic Awareness** | ❌ No | ❌ No | ❌ No ($h(n)$ only) | ✅ **Yes ($g(n) + h(n)$)** |
| **Highway Speed Benefit** | ❌ None | ❌ None | ⚠️ Partial | ✅ **Full 100 km/h Advantage** |
| **Dynamic Detour Rerouting** | ❌ Slow | ❌ Inefficient | ⚠️ Suboptimal | ✅ **Instant Optimal Detour** |

---

## 🚀 5. How to Run in VS Code

### 1. Run the C CAD Engine
Open the VS Code Terminal (`Ctrl + ~`) and execute:
```powershell
gcc -g project.c -o project.exe
.\project.exe
```
Or click the **Run Code** play button on `project.c`.

**Interactive Options**:
- **Option 1**: View all 12 hospitals ranked by live travel time and ICU capacity.
- **Option 2**: Auto-dispatch to the fastest emergency hospital.
- **Option 3**: Benchmark all 4 algorithms (BFS, DFS, GBFS, A\*) to any selected hospital.
- **Option 4**: Change incident location to any point in the 50 km region (e.g. Cyber City Toll, Pari Chowk, or Kundli Border).
- **Option 5**: Inject dynamic traffic scenarios (e.g. multi-tanker highway collision or monsoon flood).
- **Option 6**: Export live map data to `simulation_data.js`.

### 2. Launch the Interactive OpenStreetMap Visualizer
1. In VS Code, right-click **`visualizer.html`** and select **Open with Live Server** (or open `visualizer.html` directly in your browser).
2. **Interactive Map Features**:
   - Real OpenStreetMap street tiles with a glowing **50 KM Emergency Perimeter Circle** and range rings (25 km and 50 km).
   - **Click ANYWHERE on the map** to drop an emergency incident: the system will immediately recalculate and re-rank all 12 hospitals!
   - Select any hospital card from the sidebar to inspect its route.
   - Click **🚨 Dispatch Vehicle** to watch an animated ambulance with flashing emergency beacons drive along the optimal highway route in real time.
