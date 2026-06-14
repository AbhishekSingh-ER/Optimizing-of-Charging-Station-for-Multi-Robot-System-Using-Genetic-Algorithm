import random
from copy import deepcopy
from utils.reachability import (
    manhattan_distance, unreachable_robots, all_robots_reachable
)

class ImprovedGridGAPlanner:
    def __init__(self, grid_size, max_stations=20, pop_size=400, generations=1000, crossover_rate=0.85, mutation_rate=0.05, rng=None):
        self.grid_size = grid_size
        self.max_stations = max_stations
        self.pop_size = pop_size
        self.generations = generations
        self.cr = crossover_rate
        self.mr = mutation_rate
        self.rng = rng or random.Random()
        self.adaptive_mutation = True
        self.stagnation_limit = 400

    def _random_individual(self):
        coords = []
        all_points = []
        active = []
        
        for pos in self.robot_positions:
            all_points.append(pos)
        all_points.append(self.target_pos)
        
        for i in range(self.max_stations):
            r = self.rng.random()
            if r < 0.7:
                ref_point = self.rng.choice(all_points)
                x = ref_point[0] + self.rng.randint(-3, 3)
                if x < 0:
                    x = 0
                elif x >= self.grid_size:
                    x = self.grid_size - 1
                    
                y = ref_point[1] + self.rng.randint(-3, 3)
                if y < 0:
                    y = 0
                elif y >= self.grid_size:
                    y = self.grid_size - 1
            else:
                x = self.rng.randint(0, self.grid_size - 1)
                y = self.rng.randint(0, self.grid_size - 1)
            
            coords.append((x, y))
        
        for i in range(self.max_stations):
            value = self.rng.choice([0, 1])
            active.append(value)
        
        total = sum(active)
        if total == 0:
            index = self.rng.randint(0, self.max_stations - 1)
            active[index] = 1
        
        individual = {}
        individual['coords'] = coords
        individual['active'] = active
        return individual

    def _decode_active_stations(self, ind):
        result = []
        for coord, active in zip(ind['coords'], ind['active']):
            if active == 1:
                result.append(coord)
        return result

    def fitness(self, ind, robot_positions, target_pos, capacity):
        stations = self._decode_active_stations(ind)
        num_stations = len(stations)
        
        unreachable_count = unreachable_robots(
            target_pos, robot_positions, stations, capacity,
            visited_robots=None, visited_stations=None
        )
        
        if all_robots_reachable(robot_positions, target_pos, stations, capacity) == False:
            return 1000000 + unreachable_count * 10000 + num_stations * 1000
        
        fitness = num_stations * 1000
        coverage_penalty = 0
        all_important_points = robot_positions + [target_pos]
        
        for station in stations:
            helped_points = 0
            for point in all_important_points:
                if manhattan_distance(station, point) <= capacity:
                    helped_points += 1
            coverage_penalty += max(0, 5 - helped_points)
        
        fitness += coverage_penalty * 10
        return fitness

    def _tournament_select(self, population, fitnesses, k=10):
        best_index = self.rng.randint(0, len(population) - 1)
        for i in range(k - 1):
            random_index = self.rng.randint(0, len(population) - 1)
            if fitnesses[random_index] < fitnesses[best_index]:
                best_index = random_index
        selected_individual = deepcopy(population[best_index])
        return selected_individual

    def _crossover(self, parent1, parent2):
        child1 = deepcopy(parent1)
        child2 = deepcopy(parent2)
        chance = self.rng.random()
        
        if chance < self.cr:
            strategy = self.rng.choice(['two_point', 'uniform', 'segment'])
            
            if strategy == 'two_point':
                p1 = self.rng.randint(1, self.max_stations - 2)
                p2 = self.rng.randint(p1 + 1, self.max_stations - 1)
                for i in range(p1, p2):
                    child1['coords'][i] = parent2['coords'][i]
                    child1['active'][i] = parent2['active'][i]
                    child2['coords'][i] = parent1['coords'][i]
                    child2['active'][i] = parent1['active'][i]
            
            elif strategy == 'uniform':
                for i in range(self.max_stations):
                    if self.rng.random() < 0.5:
                        child1['coords'][i] = parent2['coords'][i]
                        child1['active'][i] = parent2['active'][i]
                        child2['coords'][i] = parent1['coords'][i]
                        child2['active'][i] = parent1['active'][i]
            
            elif strategy == 'segment':
                active1 = []
                active2 = []
                for i in range(self.max_stations):
                    if parent1['active'][i] == 1:
                        active1.append(i)
                    if parent2['active'][i] == 1:
                        active2.append(i)
                
                if len(active1) > 0 and len(active2) > 0:
                    idx1 = self.rng.choice(active1)
                    idx2 = self.rng.choice(active2)
                    child1['coords'][idx1] = parent2['coords'][idx2]
                    child1['active'][idx1] = parent2['active'][idx2]
                    child2['coords'][idx2] = parent1['coords'][idx1]
                    child2['active'][idx2] = parent1['active'][idx1]
        
        return child1, child2

    def _mutate(self, ind, mutation_strength=1.0):
        for i in range(self.max_stations):
            chance = self.rng.random()
            if chance < self.mr * mutation_strength:
                x = ind['coords'][i][0]
                y = ind['coords'][i][1]
                
                max_step = self.grid_size // 10
                if max_step < 1:
                    max_step = 1
                    
                step_x = self.rng.randint(-max_step, max_step)
                step_y = self.rng.randint(-max_step, max_step)
                
                new_x = x + step_x
                new_y = y + step_y
                
                if new_x < 0:
                    new_x = 0
                if new_x >= self.grid_size:
                    new_x = self.grid_size - 1
                if new_y < 0:
                    new_y = 0
                if new_y >= self.grid_size:
                    new_y = self.grid_size - 1
                    
                ind['coords'][i] = (new_x, new_y)
            
            chance_toggle = self.rng.random()
            if chance_toggle < self.mr * 0.1 * mutation_strength:
                if ind['active'][i] == 1:
                    ind['active'][i] = 0
                else:
                    ind['active'][i] = 1
        
        total_active = sum(ind['active'])
        if total_active == 0:
            random_index = self.rng.randint(0, self.max_stations - 1)
            ind['active'][random_index] = 1

    def run(self, robot_positions, target_pos, capacity):
        """Run improved GA to find minimal stations with early stopping"""
        self.robot_positions = []
        for x, y in robot_positions:
            x = int(x)
            y = int(y)
            self.robot_positions.append((x, y))
        
        x = int(target_pos[0])
        y = int(target_pos[1])
        self.target_pos = (x, y)
        
        robot_positions = self.robot_positions
        target_pos = self.target_pos
        
        # Initialize population
        population = []
        for i in range(self.pop_size):
            individual = self._random_individual()
            population.append(individual)
        
        best_individual = None
        best_fitness = float('inf')
        best_stations = []
        
        # Stagnation tracking
        stagnation_count = 0
        previous_best = float('inf')
        
        # Track if we should continue running
        continue_running = True
        
        for generation in range(self.generations):
            if not continue_running:
                break
            
            current_mutation_strength = 1.0
            immigrant_count = 0
            
            if self.adaptive_mutation == True:
                if stagnation_count > self.stagnation_limit // 2:
                    current_mutation_strength = 2.0
                if stagnation_count > self.stagnation_limit:
                    current_mutation_strength = 4.0
                    immigrant_count = self.pop_size // 5
            
            # Evaluate fitness
            fitnesses = []
            for ind in population:
                fitness_val = self.fitness(ind, robot_positions, target_pos, capacity)
                fitnesses.append(fitness_val)
                
                if fitness_val < best_fitness:
                    best_fitness = fitness_val
                    best_individual = deepcopy(ind)
                    best_stations = self._decode_active_stations(best_individual)
            
            if best_fitness < previous_best:
                stagnation_count = 0
                previous_best = best_fitness
            else:
                stagnation_count += 1
            
 
            if generation % 100 == 0 or generation < 10:
                stations_count = len(best_stations)
                reachable = all_robots_reachable(
                    robot_positions, target_pos, best_stations, capacity
                )
                status = "✓" if reachable else "✗"
                print(f"Gen {generation}: {status} Stations={stations_count}, "
                      f"Fitness={best_fitness:.2f}, Stagnation={stagnation_count}")
            
            #Early Termination 
            if generation >= 800:
                if best_fitness < 1000000:
                    if stagnation_count > 100:
                        print(f"Gen {generation}: Early stop due to stagnation of feasible solution.")
                        continue_running = False
            
            new_population = [best_individual]
            
            if immigrant_count > 0:
                for i in range(immigrant_count):
                    new_individual = self._random_individual()
                    new_population.append(new_individual)
            
            while len(new_population) < self.pop_size:
                parent1 = self._tournament_select(population, fitnesses)
                parent2 = self._tournament_select(population, fitnesses)
                child1, child2 = self._crossover(parent1, parent2)
                self._mutate(child1, current_mutation_strength)
                self._mutate(child2, current_mutation_strength)
                new_population.extend([child1, child2])
            
            population = new_population[:self.pop_size]
        
        # Final validation
        final_stations = self._decode_active_stations(best_individual)
        success = all_robots_reachable(robot_positions, target_pos, final_stations, capacity)
        
        if success and len(final_stations) > 1:
            optimized_stations = self._remove_redundant_stations(
                robot_positions, target_pos, final_stations, capacity
            )
            if all_robots_reachable(robot_positions, target_pos, optimized_stations, capacity):
                final_stations = optimized_stations
        
        return {
            'stations': final_stations,
            'stations_count': len(final_stations),
            'success': success,
            'fitness': best_fitness,
            'generations_used': min(generation + 1, self.generations)
        }

    def _remove_redundant_stations(self, robot_positions, target_pos, stations, capacity):
    
        if len(stations) <= 1:
            return stations
        
        result = stations.copy()
        i = len(result) - 1
        
        while i >= 0:
            test_stations = result[:i] + result[i+1:]
            if all_robots_reachable(robot_positions, target_pos, test_stations, capacity):
                result.pop(i)
                i = len(result)
            else:
                i -= 1
        
        return result