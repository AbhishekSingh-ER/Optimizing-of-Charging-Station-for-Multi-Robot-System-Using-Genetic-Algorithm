
import csv
import math
import random
from copy import deepcopy

def manhattan_distance(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])

def reachable_with_stations(robot_pos, target_pos, stations, capacity):
    nodes = [robot_pos] + stations + [target_pos]
    n = len(nodes)
    adj = [[] for _ in range(n)]
    for i in range(n):
        for j in range(n):
            if i != j and manhattan_distance(nodes[i], nodes[j]) <= capacity + 1e-9:
                adj[i].append(j)
    q = [0]
    seen = {0}
    while q:
        u = q.pop(0)
        if u == n-1:
            return True
        for v in adj[u]:
            if v not in seen:
                seen.add(v)
                q.append(v)
    return False

def all_robots_reachable(robot_positions, target_pos, stations, capacity):
    for rpos in robot_positions:
        if not reachable_with_stations(rpos, target_pos, stations, capacity):
            return False
    return True

def find_grid_path(start, end, capacity, stations):
    if manhattan_distance(start, end) <= capacity:
        return [start, end]
    
    all_points = [start] + stations + [end]
    n = len(all_points)

    graph = {}
    for i in range(n):
        graph[i] = []
        for j in range(n):
            if i != j and manhattan_distance(all_points[i], all_points[j]) <= capacity:
                graph[i].append(j)
    
    parent = [-1] * n
    visited = [False] * n
    queue = [0]
    visited[0] = True
    
    while queue:
        current = queue.pop(0)
        if current == n-1: 
            path = []
            node = current
            while node != -1:
                path.append(all_points[node])
                node = parent[node]
            return path[::-1]
        
        for neighbor in graph[current]:
            if not visited[neighbor]:
                visited[neighbor] = True
                parent[neighbor] = current
                queue.append(neighbor)
    
    return None

# ----------------------------- Genetic Algorithm -----------------------------

class GAPlanner:
    def __init__(self, bounds, max_stations=20, pop_size=350, generations=3000,crossover_rate=1.0, mutation_rate=0.5, capacity_penalty=2500,station_penalty=2500, rng=None):
        
        self.min_x, self.min_y = bounds[0]
        self.max_x, self.max_y = bounds[1]
        self.max_stations = max_stations
        self.pop_size = pop_size
        self.generations = generations
        self.cr = crossover_rate
        self.mr = mutation_rate
        self.capacity_penalty = capacity_penalty
        self.station_penalty = station_penalty
        self.rng = rng or random.Random()

    def _random_individual(self):
        coords = []
        for _ in range(self.max_stations):
            x = self.rng.randint(int(self.min_x), int(self.max_x))
            y = self.rng.randint(int(self.min_y), int(self.max_y))
            coords.append((x, y))
        
        active = [self.rng.choice([0, 1]) for _ in range(self.max_stations)]
        if sum(active) == 0:
            active[self.rng.randrange(self.max_stations)] = 1
        return {'coords': coords, 'active': active}

    def _decode_active_stations(self, ind):
        return [ (int(round(x)), int(round(y)) ) for (x,y),a in zip(ind['coords'], ind['active']) if a==1 ]

    def fitness(self, ind, robot_positions, target_pos, capacity):
        stations = self._decode_active_stations(ind)

        unreachable_count = 0
        for rpos in robot_positions:
            if not reachable_with_stations(rpos, target_pos, stations, capacity):
                unreachable_count += 1

        fit = unreachable_count * self.capacity_penalty

        fit += len(stations) * self.station_penalty

        if stations and unreachable_count == 0:
            path_score = 0.0
            for s in stations:
                min_dist = min([manhattan_distance(s, r) for r in robot_positions] + [manhattan_distance(s, target_pos)])
                path_score += min_dist
            fit += path_score * 0.05
        
        return fit, unreachable_count

    def _tournament_select(self, population, fitnesses, k=3):
        best = None
        for _ in range(k):
            i = self.rng.randrange(len(population))
            if best is None or fitnesses[i][0] < fitnesses[best][0]:
                best = i
        return deepcopy(population[best])

    def _crossover(self, a, b):
        child1 = deepcopy(a)
        child2 = deepcopy(b)
        
        if self.rng.random() < self.cr:
            point1 = self.rng.randrange(self.max_stations)
            point2 = self.rng.randrange(point1 + 1, self.max_stations + 1)

            for i in range(point1, point2):
                child1['coords'][i] = b['coords'][i]
                child2['coords'][i] = a['coords'][i]

            for i in range(point1, point2):
                child1['active'][i] = b['active'][i]
                child2['active'][i] = a['active'][i]
                
        return child1, child2

    def _mutate(self, ind):
        for i in range(self.max_stations):
            if self.rng.random() < self.mr:
                x, y = ind['coords'][i]
                step_size = self.rng.choice([-2, -1, 1, 2])
                if self.rng.random() < 0.5:
                    nx = min(max(self.min_x, x + step_size), self.max_x)
                    ny = y
                else: 
                    nx = x
                    ny = min(max(self.min_y, y + step_size), self.max_y)
                ind['coords'][i] = (nx, ny)
            
            if self.rng.random() < self.mr * 0.5:
                ind['active'][i] = 1 - ind['active'][i]

        if sum(ind['active']) == 0:
            ind['active'][self.rng.randrange(self.max_stations)] = 1

    def run(self, robot_positions, target_pos, capacity):
        robot_positions = [(int(round(x)), int(round(y))) for x, y in robot_positions]
        target_pos = (int(round(target_pos[0])), int(round(target_pos[1])))
        
        pop = [self._random_individual() for _ in range(self.pop_size)]
        best = None
        best_fit = float('inf')
        best_stations = []
        best_unreachable = 0
        
        for gen in range(self.generations):

            fitness_data = [self.fitness(ind, robot_positions, target_pos, capacity) for ind in pop]
            fits = [data[0] for data in fitness_data] 
            unreachables = [data[1] for data in fitness_data] 
            

            for i, (ind, f) in enumerate(zip(pop, fits)):
                if f < best_fit:
                    best_fit = f
                    best = deepcopy(ind)
                    best_stations = self._decode_active_stations(best)
                    best_unreachable = unreachables[i] 
 
                    if f == 0:
                        break
            
            if gen % 50 == 0:
                stations_used = len(best_stations)
                print(f"Gen {gen}: Unreachable={best_unreachable}, Stations={stations_used}, Fitness={best_fit:.1f}")
            
            if best_fit == 0:
                break
        
            newpop = []
            newpop.append(deepcopy(best))
            
            while len(newpop) < self.pop_size:
                p1 = self._tournament_select(pop, fitness_data)  
                p2 = self._tournament_select(pop, fitness_data)
                c1, c2 = self._crossover(p1, p2)
                self._mutate(c1)
                self._mutate(c2)
                newpop.append(c1)
                if len(newpop) < self.pop_size:
                    newpop.append(c2)
            pop = newpop
        
        final_stations = self._decode_active_stations(best)
        final_unreachable = sum(1 for rpos in robot_positions if not reachable_with_stations(rpos, target_pos, final_stations, capacity))
        
        if final_unreachable > 0:
            print(f"WARNING: {final_unreachable} robots cannot reach target.")
        
        return {'stations': final_stations, 'active_flags': best['active'], 'fitness': best_fit, 'unreachable': final_unreachable}

# ----------------------------- CSV processing -----------------------------

def detect_columns(header):
    cols = [h.strip() for h in header]
    capacity_idx = None
    tx_idx = None
    ty_idx = None
    robot_indices = []
    
    for i, c in enumerate(cols):
        low = c.lower()
        if low == 'capacity':
            capacity_idx = i
        if low == 'target_x':
            tx_idx = i
        if low == 'target_y':
            ty_idx = i

    x_indices = {}
    for i, c in enumerate(cols):
        low = c.lower()
        if low.endswith('_x') and 'target' not in low:
            prefix = low[:-2]
            if prefix.startswith('r') and prefix[1:].isdigit():
                x_indices[prefix] = i
    
    for i, c in enumerate(cols):
        low = c.lower()
        if low.endswith('_y') and 'target' not in low:
            prefix = low[:-2]
            if prefix in x_indices:
                robot_indices.append((x_indices[prefix], i))
    
    return {
        'capacity_idx': capacity_idx,
        'target_x_idx': tx_idx,
        'target_y_idx': ty_idx,
        'robot_pairs': robot_indices
    }

def process_dataset(input_csv='robot_dataset.csv',output_csv='robot_dataset_with_stations.csv', max_stations=20, pop_size=350, generations=3000, grid_padding=15):
    
    rows = []
    with open(input_csv, newline='') as f:
        reader = csv.reader(f)
        header = next(reader)
        meta = detect_columns(header)
        for r in reader:
            rows.append(r)

    all_x = []
    all_y = []
    for r in rows:
        for xi, yi in meta['robot_pairs']:
            try:
                all_x.append(float(r[xi]))
                all_y.append(float(r[yi]))
            except:
                pass
        if meta['target_x_idx'] is not None and meta['target_y_idx'] is not None:
            try:
                all_x.append(float(r[meta['target_x_idx']]))
                all_y.append(float(r[meta['target_y_idx']]))
            except:
                pass
    
    if not all_x:
        min_x, max_x, min_y, max_y = 0, 50, 0, 50
    else:
        min_x = math.floor(min(all_x)) - grid_padding
        max_x = math.ceil(max(all_x)) + grid_padding
        min_y = math.floor(min(all_y)) - grid_padding
        max_y = math.ceil(max(all_y)) + grid_padding

    min_x, max_x, min_y, max_y = int(min_x), int(max_x), int(min_y), int(max_y)

    planner = GAPlanner(bounds=((min_x, min_y), (max_x, max_y)),max_stations=max_stations,pop_size=pop_size,generations=generations)

    new_header = header[:]
    for i in range(1, max_stations+1):
        new_header.append(f'Station_{i}_x')
        new_header.append(f'Station_{i}_y')
    new_header.append('Stations_used')

    output_rows = []
    successful_rows = 0
    
    for r_index, r in enumerate(rows):
        print(f"\nProcessing row {r_index + 1}/{len(rows)}...")

        robot_positions = []
        for xi, yi in meta['robot_pairs']:
            try:
                rx = float(r[xi]); ry = float(r[yi])
                robot_positions.append((rx, ry))
            except:
                pass

        if meta['target_x_idx'] is not None and meta['target_y_idx'] is not None:
            try:
                tx = float(r[meta['target_x_idx']]); ty = float(r[meta['target_y_idx']])
                target_pos = (tx, ty)
            except:
                target_pos = ((min_x+max_x)/2, (min_y+max_y)/2)
        else:
            target_pos = ((min_x+max_x)/2, (min_y+max_y)/2)
        
        if meta['capacity_idx'] is not None:
            try:
                capacity = float(r[meta['capacity_idx']])
            except:
                capacity = 5.0
        else:
            capacity = 5.0

        if not robot_positions:
            stations = []
            stations_used = 0
            print("No robots detected in this row")
        else:
            print(f"Robots: {len(robot_positions)}, Target: {target_pos}, Capacity: {capacity}")
            print("Using Manhattan distance (grid movement: up, down, left, right)")
            res = planner.run(robot_positions, target_pos, capacity)
            stations = res['stations']
            stations_used = len(stations)
            actual_unreachable = res['unreachable']
            
            if actual_unreachable == 0:
                successful_rows += 1
                print(f"✓ SUCCESS: All robots can reach target using {stations_used} stations")

                if robot_positions:
                    sample_path = find_grid_path(robot_positions[0], target_pos, capacity, stations)
                    if sample_path:
                        print(f"Sample path for Robot 1: {len(sample_path)} steps")
            else:
                print(f"✗ WARNING: {actual_unreachable} robots cannot reach target")

        appended = []
        for i in range(max_stations):
            if i < stations_used:
                appended += [stations[i][0], stations[i][1]]
            else:
                appended += ['', '']
        appended.append(stations_used)
        output_rows.append(r + [str(x) for x in appended])

    with open(output_csv, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(new_header)
        writer.writerows(output_rows)

    print(f'\nDone. Successfully processed {successful_rows}/{len(rows)} rows.')
    print(f'Wrote results to {output_csv}.')

# ----------------------------- MAIN -----------------------------

if __name__ == '__main__':
    input_csv     = input("Enter input filename (with .csv extension): ")
    output_csv    = input("Enter output filename (with .csv extension): ")
    max_stations  = 20
    pop_size      = 350
    generations   = 3000
    grid_padding  = 15

    process_dataset(
        input_csv=input_csv,
        output_csv=output_csv,
        max_stations=max_stations,
        pop_size=pop_size,
        generations=generations,
        grid_padding=grid_padding
    )
