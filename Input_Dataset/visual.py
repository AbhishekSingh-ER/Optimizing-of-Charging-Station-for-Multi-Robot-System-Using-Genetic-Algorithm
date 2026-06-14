import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
import networkx as nx
import os

from collections import deque


def create_grid_graph(grid_size):
    """Create a grid graph with Manhattan movement"""
    G = nx.Graph()
    
    # Add all grid nodes
    for x in range(grid_size + 1):
        for y in range(grid_size + 1):
            G.add_node((x, y))
    
    # Add edges for Manhattan movement (up, down, left, right)
    for x in range(grid_size + 1):
        for y in range(grid_size + 1):
            if x < grid_size:
                G.add_edge((x, y), (x + 1, y), weight=1)
            if x > 0:
                G.add_edge((x, y), (x - 1, y), weight=1)
            if y < grid_size:
                G.add_edge((x, y), (x, y + 1), weight=1)
            if y > 0:
                G.add_edge((x, y), (x, y - 1), weight=1)
    
    return G

def manhattan_distance(start, end):
    return abs(start[0] - end[0]) + abs(start[1] - end[1])

def can_robot_reach_target(target, robots, stations, capacity, visited_robots=None, visited_stations=None):
    if visited_robots is None:
        visited_robots = set()
    if visited_stations is None:
        visited_stations = set()

    queue = deque([target])
    visited_targets = {target}

    while queue:
        curr_target = queue.popleft()

        for robot in robots:
            if robot not in visited_robots and manhattan_distance(robot, curr_target) <= capacity:
                visited_robots.add(robot)

        for station in stations:
            if station not in visited_stations and manhattan_distance(station, curr_target) <= capacity:
                visited_stations.add(station)
                if station not in visited_targets:
                    visited_targets.add(station)
                    queue.append(station)

    return visited_robots

def find_shortest_path(grid_size, start, end):
    """Find shortest path using BFS (only horizontal/vertical moves)"""
    directions = [(0, 1), (1, 0), (0, -1), (-1, 0)]
    
    queue = deque([(start, [start])])
    visited = {start}
    
    while queue:
        (x, y), path = queue.popleft()
        
        if (x, y) == end:
            return path
        
        for dx, dy in directions:
            nx_pos, ny_pos = x + dx, y + dy
            if 0 <= nx_pos <= grid_size and 0 <= ny_pos <= grid_size:
                new_pos = (nx_pos, ny_pos)
                if new_pos not in visited:
                    visited.add(new_pos)
                    queue.append((new_pos, path + [new_pos]))
    
    return None

def find_path_to_target(start, target, stations, capacity, grid_size):
    """Find path from robot to target using stations if needed"""
    # First try direct path to target
    path = find_shortest_path(grid_size, start, target)
    if path and len(path) - 1 <= capacity:
        return path, []
    
    # If direct path not possible, try via stations
    best_path = None
    best_stations_used = []
    
    # Try single station
    for station in stations:
        path_to_station = find_shortest_path(grid_size, start, station)
        if path_to_station and len(path_to_station) - 1 <= capacity:
            path_from_station = find_shortest_path(grid_size, station, target)
            if path_from_station and len(path_from_station) - 1 <= capacity:
                combined_path = path_to_station + path_from_station[1:]
                if best_path is None or len(combined_path) < len(best_path):
                    best_path = combined_path
                    best_stations_used = [station]
    
    if best_path:
        return best_path, best_stations_used
    
    # Try multiple stations (BFS through stations)
    queue = deque([(start, [start], [])])
    visited = {start: 0}
    
    while queue:
        current_pos, path, stations_used = queue.popleft()
        
        # Try to reach target from current position
        path_to_target = find_shortest_path(grid_size, current_pos, target)
        if path_to_target and len(path_to_target) - 1 <= capacity:
            final_path = path + path_to_target[1:]
            return final_path, stations_used
        
        # Try to reach stations from current position
        for station in stations:
            if station not in stations_used:
                path_to_station = find_shortest_path(grid_size, current_pos, station)
                if path_to_station and len(path_to_station) - 1 <= capacity:
                    new_path = path + path_to_station[1:]
                    new_stations = stations_used + [station]
                    
                    if station not in visited or len(new_path) < visited[station]:
                        visited[station] = len(new_path)
                        queue.append((station, new_path, new_stations))
    
    return None, []

def build_charging_network(robot_pos, target_pos, stations, capacity):
    """Build a network graph where edges exist between points within charging capacity"""
    # All points: robot, stations, target
    all_points = [robot_pos] + [station[1:] for station in stations] + [target_pos]
    point_names = ['Robot'] + [station[0] for station in stations] + ['Target']
    
    # Create network graph
    network = nx.Graph()
    
    # Add all nodes
    for i, (point, name) in enumerate(zip(all_points, point_names)):
        network.add_node(i, pos=point, name=name)
    
    # Add edges between points that are within charging range
    for i in range(len(all_points)):
        for j in range(i + 1, len(all_points)):
            dist = manhattan_distance(all_points[i], all_points[j])
            if dist <= capacity:
                network.add_edge(i, j, weight=dist)
    
    return network, all_points, point_names

def find_path_through_charging_network(G, start, target, all_stations, capacity):
    """Find path using charging station network with multi-hop capability"""
    start = (round(start[0]), round(start[1]))
    target = (round(target[0]), round(target[1]))
    
    # Build the charging network
    network, all_points, point_names = build_charging_network(start, target, all_stations, capacity)
    
    # Find path in the charging network
    try:
        path_indices = nx.shortest_path(network, source=0, target=len(all_points)-1)
        
        # Reconstruct the complete grid path
        complete_path = [start]
        total_steps = 0
        stations_used = []
        
        for k in range(len(path_indices) - 1):
            current_idx = path_indices[k]
            next_idx = path_indices[k + 1]
            
            # Get grid path between these points
            current_point = all_points[current_idx]
            next_point = all_points[next_idx]
            
            try:
                segment_path = nx.shortest_path(G, source=current_point, target=next_point, weight='weight')
                segment_steps = len(segment_path) - 1
                
                # Add to complete path (avoid duplicates)
                if k > 0:
                    complete_path.extend(segment_path[1:])
                else:
                    complete_path.extend(segment_path)
                
                total_steps += segment_steps
                
                # Record station usage
                if 0 < next_idx < len(all_points) - 1:  # It's a station
                    stations_used.append(point_names[next_idx])
                    
            except nx.NetworkXNoPath:
                return [], 0, "No path in grid", False
        
        # Determine path description
        if stations_used:
            path_type = f"Via {'→'.join(stations_used)}"
        else:
            path_type = "Direct"
            
        return complete_path, total_steps, path_type, True
        
    except nx.NetworkXNoPath:
        return [], 0, "No path in charging network", False

def find_comprehensive_robot_path(G, start, target, all_stations, capacity):
    """Comprehensive path finding using YOUR algorithm"""
    start = (round(start[0]), round(start[1]))
    target = (round(target[0]), round(target[1]))
    
    # Get grid size from graph
    grid_size = max(max(x, y) for x, y in G.nodes())
    
    # Extract station positions
    station_positions = [station[1:] for station in all_stations]
    
    # Use YOUR algorithm to find path
    path, stations_used = find_path_to_target(start, target, station_positions, capacity, grid_size)
    
    if path:
        steps = len(path) - 1
        
        # Determine path type
        if stations_used:
            station_names = []
            for used_station in stations_used:
                for station in all_stations:
                    if station[1:] == used_station:
                        station_names.append(station[0])
                        break
            path_type = f"Via {'→'.join(station_names)}"
        else:
            path_type = "Direct"
            
        return path, steps, path_type, True
    else:
        return [], 0, "Cannot reach target", False

def find_path_bfs_unlimited(G, start, target, all_stations, capacity):
    """BFS approach that explores all possible paths with unlimited station hops"""
    start = (round(start[0]), round(start[1]))
    target = (round(target[0]), round(target[1]))
    station_positions = [station[1:] for station in all_stations]
    station_names = [station[0] for station in all_stations]
    
    # Get grid size from graph
    grid_size = max(max(x, y) for x, y in G.nodes())
    
    # BFS queue: (current_position, path_so_far, stations_used, total_steps)
    queue = deque()
    visited = set()
    
    queue.append((start, [start], [], 0))
    visited.add(start)
    
    while queue:
        current_pos, current_path, stations_used, total_steps = queue.popleft()
        
        # Check if we can reach target directly using YOUR algorithm
        direct_path, _ = find_path_to_target(current_pos, target, [], capacity, grid_size)
        if direct_path:
            target_steps = len(direct_path) - 1
            full_path = current_path + direct_path[1:]
            final_steps = total_steps + target_steps
            if stations_used:
                path_type = f"Via {'→'.join(stations_used)}"
            else:
                path_type = "Direct"
            return full_path, final_steps, path_type, True
        
        # Explore all reachable stations using YOUR algorithm
        for i, station_pos in enumerate(station_positions):
            if station_pos not in visited:
                station_path, _ = find_path_to_target(current_pos, station_pos, [], capacity, grid_size)
                
                if station_path:
                    station_steps = len(station_path) - 1
                    new_path = current_path + station_path[1:]
                    new_stations = stations_used + [station_names[i]]
                    new_steps = total_steps + station_steps
                    
                    queue.append((station_pos, new_path, new_stations, new_steps))
                    visited.add(station_pos)
    
    return [], 0, "No path found with BFS", False

def is_robot_reachable(G, start, target, all_stations, capacity):
    """Check if robot can reach target using any path"""
    start = (round(start[0]), round(start[1]))
    target = (round(target[0]), round(target[1]))
    
    # Get grid size from graph
    grid_size = max(max(x, y) for x, y in G.nodes())
    
    # Extract station positions
    station_positions = [station[1:] for station in all_stations]
    
    # Use YOUR algorithm to check reachability
    path, _ = find_path_to_target(start, target, station_positions, capacity, grid_size)
    return path is not None

def get_robot_positions(row_data):
    """Dynamically get all robot positions from row data"""
    robot_positions = {}
    
    i = 1
    while True:
        x_col = f'R{i}_x'
        y_col = f'R{i}_y'
        
        if x_col in row_data.index and y_col in row_data.index:
            if pd.notna(row_data[x_col]) and pd.notna(row_data[y_col]):
                robot_positions[f'R{i}'] = (round(row_data[x_col]), round(row_data[y_col]))
            i += 1
        else:
            break
    
    return robot_positions

def get_station_positions(row_data):
    """Dynamically get all station positions from row data"""
    all_stations = []
    
    i = 1
    while True:
        x_col = f'Station_{i}_x'
        y_col = f'Station_{i}_y'
        
        if x_col in row_data.index and y_col in row_data.index:
            if pd.notna(row_data[x_col]) and pd.notna(row_data[y_col]):
                all_stations.append((f'S{i}', round(row_data[x_col]), round(row_data[y_col])))
            i += 1
        else:
            break
    
    return all_stations

def get_actual_station_count(row_data):
    """Get the actual number of stations from StationCount column if available"""
    if 'StationCount' in row_data.index and pd.notna(row_data['StationCount']):
        return int(row_data['StationCount'])
    return None

def analyze_connectivity(robot_pos, target_pos, stations, capacity):
    """Analyze connectivity between all points"""
    all_points = [robot_pos] + [s[1:] for s in stations] + [target_pos]
    connectivity = {}
    
    for i, point1 in enumerate(all_points):
        for j, point2 in enumerate(all_points):
            if i != j:
                dist = manhattan_distance(point1, point2)
                connectivity[(i, j)] = dist <= capacity
    
    return connectivity

def show_dataset_summary(df):
    """Show comprehensive dataset summary"""
    print("\n" + "="*60)
    print("📊 DATASET SUMMARY")
    print("="*60)
    
    total_rows = len(df)
    total_robots = 0
    total_reachable = 0
    total_unreachable = 0
    
    station_stats = {}
    failed_cases = []
    
    print("\n⏳ Analyzing dataset... This may take a moment...")
    
    for idx, row in df.iterrows():
        robots_count = 0
        i = 1
        while f"R{i}_x" in row and pd.notna(row[f"R{i}_x"]):
            robots_count += 1
            i += 1
        
        total_robots += robots_count
        
        try:
            target = (int(row["Target_x"]), int(row["Target_y"]))
            capacity = int(row["Capacity"])
            
            stations = []
            j = 1
            while f"Station_{j}_x" in row and pd.notna(row[f"Station_{j}_x"]):
                sx = int(row[f"Station_{j}_x"])
                sy = int(row[f"Station_{j}_y"])
                stations.append((sx, sy))
                j += 1
            
            reachable_count = 0
            unreachable_robots = []
            
            i = 1
            while f"R{i}_x" in row and pd.notna(row[f"R{i}_x"]):
                rx = int(row[f"R{i}_x"])
                ry = int(row[f"R{i}_y"])
                robot_pos = (rx, ry)
                
                # Create a temporary grid graph for reachability check
                grid_size = max(max(rx, ry, target[0], target[1]), max(s[0] for s in stations) if stations else 0, max(s[1] for s in stations) if stations else 0)
                G_temp = create_grid_graph(grid_size)
                
                # Use YOUR algorithm to check reachability
                path, _ = find_path_to_target(robot_pos, target, stations, capacity, grid_size)
                if path:
                    reachable_count += 1
                else:
                    unreachable_robots.append(f"R{i}")
                
                i += 1
            
            unreachable_count = robots_count - reachable_count
            total_reachable += reachable_count
            total_unreachable += unreachable_count
            
            station_count = row['StationCount']
            if pd.isna(station_count) or station_count == 'error':
                station_count = 'error'
            else:
                try:
                    station_count = int(station_count)
                except:
                    station_count = 'error'
            
            if station_count not in station_stats:
                station_stats[station_count] = 0
            station_stats[station_count] += 1
            
            if unreachable_count > 0:
                failed_cases.append({
                    'row': idx + 1,
                    'unreachable_robots': unreachable_robots,
                    'total_robots': robots_count,
                    'station_count': station_count
                })
                
        except Exception as e:
            continue
    
    print(f"\n📈 OVERALL STATISTICS:")
    print(f"   Total Rows: {total_rows}")
    print(f"   Total Robots: {total_robots}")
    if total_robots > 0:
        print(f"   Total Reachable: {total_reachable} ({total_reachable/total_robots*100:.1f}%)")
        print(f"   Total Unreachable: {total_unreachable} ({total_unreachable/total_robots*100:.1f}%)")
    
    print(f"\n🏗  STATION DISTRIBUTION:")
    for count, freq in sorted(station_stats.items()):
        percentage = (freq / total_rows) * 100
        print(f"   {count} stations: {freq} rows ({percentage:.1f}%)")
    
    print(f"\n❌ FAILED CASES ANALYSIS:")
    if failed_cases:
        print(f"   Rows with unreachable robots: {len(failed_cases)}")
        for case in failed_cases[:10]:
            print(f"   Row {case['row']}: {len(case['unreachable_robots'])}/{case['total_robots']} "
                  f"unreachable - Robots: {case['unreachable_robots'][:5]}" + 
                  ("..." if len(case['unreachable_robots']) > 5 else ""))
        if len(failed_cases) > 10:
            print(f"   ... and {len(failed_cases) - 10} more failed cases")
    else:
        print("   🎉 All robots can reach target in all rows!")
    
    print(f"\n🔋 CAPACITY ANALYSIS:")
    try:
        capacities = df['Capacity'].value_counts().sort_index()
        for cap, freq in capacities.items():
            print(f"   Capacity {cap}: {freq} rows")
    except:
        print("   Capacity data not available")
    
    print("\n" + "="*60)

def visualize_smart_robot_paths(row_data, grid_size, row_number):
    """Improved visualization with YOUR path finding algorithm"""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(22, 10))
    
    capacity = int(row_data['Capacity'])
    target_x = round(row_data['Target_x'])
    target_y = round(row_data['Target_y'])
    target = (target_x, target_y)
    
    robot_positions = get_robot_positions(row_data)
    all_stations = get_station_positions(row_data)
    
    actual_station_count = get_actual_station_count(row_data)
    if actual_station_count is not None:
        all_stations = all_stations[:actual_station_count]
    
    robot_names = sorted(robot_positions.keys())
    
    G = create_grid_graph(grid_size)
    
    base_colors = ['#FF6B6B', '#4ECDC4', '#45B7D1', '#96CEB4', '#FFEAA7', '#DDA0DD', '#98D8C8', '#F7DC6F', '#A569BD', '#48C9B0', '#EB984E', '#85C1E9', '#F8C471', '#82E0AA', '#BB8FCE']
    colors = base_colors[:len(robot_names)]
    
    print(f"\n{'='*60}")
    print(f"ROW {row_number} - YOUR ALGORITHM PATH ANALYSIS")
    print(f"{'='*60}")
    print(f"Grid: {grid_size}x{grid_size}, Capacity: {capacity}")
    print(f"Target: {target}")
    print(f"Available Stations: {len(all_stations)}")
    if actual_station_count is not None:
        print(f"Actual Stations (from StationCount): {actual_station_count}")
    print(f"Total Robots: {len(robot_names)}")
    
    print("Robot Positions:")
    for robot, pos in robot_positions.items():
        print(f"  {robot}: {pos}")
    
    print("Station Positions:")
    for station in all_stations:
        print(f"  {station[0]}: {station[1:]}")
    
    # MAIN VISUALIZATION
    ax1.set_xlim(-0.5, grid_size + 0.5)
    ax1.set_ylim(-0.5, grid_size + 0.5)
    ax1.set_xticks(np.arange(0, grid_size + 1, 1))
    ax1.set_yticks(np.arange(0, grid_size + 1, 1))
    ax1.grid(True, linestyle='--', alpha=0.3, color='blue')
    ax1.set_aspect('equal')
    
    for x in range(grid_size + 1):
        for y in range(grid_size + 1):
            ax1.add_patch(plt.Rectangle((x-0.5, y-0.5), 1, 1, facecolor='white', alpha=0.3, edgecolor='lightgray', linewidth=0.5))
    
    ax1.plot(target_x, target_y, 'r*', markersize=30, markeredgecolor='darkred', markeredgewidth=3, zorder=100, label='Target')
    ax1.text(target_x + 0.2, target_y + 0.2, 'TARGET', fontweight='bold', color='darkred', fontsize=12, zorder=100)
    
    for station_name, s_x, s_y in all_stations:
        ax1.plot(s_x, s_y, 's', color='#2E8B57', markersize=16, markeredgecolor='darkgreen', markeredgewidth=2, zorder=50)
        ax1.text(s_x + 0.2, s_y + 0.2, station_name, fontweight='bold', fontsize=12, zorder=51, 
                bbox=dict(boxstyle="round,pad=0.3", facecolor='white', alpha=0.9))
    
    successful_robots = 0
    failed_robots = []
    path_details = []
    
    for i, robot in enumerate(robot_names):
        color = colors[i % len(colors)]
        start_pos = robot_positions[robot]
        
        print(f"\n--- {robot} Path Calculation ---")
        print(f"Start: {start_pos}")
        
        # First check if robot is reachable at all using YOUR algorithm
        is_reachable = is_robot_reachable(G, start_pos, target, all_stations, capacity)
        
        if not is_reachable:
            # Robot cannot reach target by any path
            ax1.plot(start_pos[0], start_pos[1], 'X', color='red', markersize=20, markeredgecolor='darkred', markeredgewidth=3, zorder=90)
            ax1.text(start_pos[0] + 0.2, start_pos[1] + 0.2, f"{robot} (FAILED)", fontweight='bold', fontsize=12, zorder=91, 
                    bbox=dict(boxstyle="round,pad=0.3", facecolor='red', alpha=0.7))
            failed_robots.append(robot)
            path_details.append(f"✗ {robot}: FAILED - Cannot reach target")
            print(f"Result: FAILED - Robot cannot reach target using any path")
            continue
        
        # Use YOUR algorithm to find actual path
        path, steps, path_type, success = find_comprehensive_robot_path(G, start_pos, target, all_stations, capacity)
        
        if success:
            ax1.plot(start_pos[0], start_pos[1], 'o', color=color, markersize=16, markeredgecolor='black', markeredgewidth=2, zorder=90)
            ax1.text(start_pos[0] + 0.2, start_pos[1] + 0.2, robot, fontweight='bold', fontsize=12, zorder=91, 
                    bbox=dict(boxstyle="round,pad=0.3", facecolor=color, alpha=0.7))
            successful_robots += 1
            
            if path and len(path) > 1:
                path_x, path_y = zip(*path)
                ax1.plot(path_x, path_y, color=color, linestyle='-', alpha=0.8, linewidth=3, zorder=40, label=f'{robot} Path')
                ax1.scatter(path_x, path_y, color=color, s=20, alpha=0.6, zorder=41)
                
                if len(path) > 1:
                    arrow_indices = range(0, len(path)-1, max(1, len(path)//6))
                    for idx in arrow_indices:
                        if idx < len(path)-1:
                            dx = path[idx+1][0] - path[idx][0]
                            dy = path[idx+1][1] - path[idx][1]
                            if dx != 0 or dy != 0:
                                ax1.arrow(path[idx][0], path[idx][1], dx*0.3, dy*0.3, 
                                         head_width=0.2, head_length=0.2, fc=color, ec=color, alpha=0.8, zorder=42)
            
            status = "✓"
            path_details.append(f"{status} {robot}: {path_type} ({steps} steps)")
            print(f"Result: {path_type} - {steps} total steps - SUCCESS")
        else:
            # Even though theoretically reachable, no practical path found
            ax1.plot(start_pos[0], start_pos[1], 'X', color='red', markersize=20, markeredgecolor='darkred', markeredgewidth=3, zorder=90)
            ax1.text(start_pos[0] + 0.2, start_pos[1] + 0.2, f"{robot} (FAILED)", fontweight='bold', fontsize=12, zorder=91, 
                    bbox=dict(boxstyle="round,pad=0.3", facecolor='red', alpha=0.7))
            failed_robots.append(robot)
            path_details.append(f"✗ {robot}: FAILED - No viable path found")
            print(f"Result: FAILED - No viable path found despite theoretical reachability")
    
    ax1.set_xlabel('X Coordinate', fontsize=12, fontweight='bold')
    ax1.set_ylabel('Y Coordinate', fontsize=12, fontweight='bold')
    ax1.set_title(f'ROW {row_number} - YOUR ALGORITHM PATH FINDING\nCapacity: {capacity}', fontsize=14, fontweight='bold', pad=15)
    
    # INFORMATION PANEL
    ax2.axis('off')
    ax2.set_xlim(0, 1)
    ax2.set_ylim(0, 1)
    
    ax2.text(0.5, 0.95, f'ROW {row_number} - ANALYSIS', fontsize=16, fontweight='bold', ha='center', va='center', 
             bbox=dict(boxstyle="round,pad=0.5", facecolor='lightblue', alpha=0.9))
    
    success_rate = (successful_robots / len(robot_names)) * 100 if len(robot_names) > 0 else 0
    status_color = 'lightgreen' if successful_robots == len(robot_names) else 'lightcoral' if successful_robots == 0 else 'lightyellow'
    status_text = f"SUCCESS: {successful_robots}/{len(robot_names)} robots ({success_rate:.1f}%)"
    ax2.text(0.5, 0.88, status_text, fontsize=14, fontweight='bold', ha='center', va='center', 
             bbox=dict(boxstyle="round,pad=0.5", facecolor=status_color, alpha=0.9))
    
    y_position = 0.78
    if failed_robots:
        failed_text = f"FAILED ROBOTS:\n" + "\n".join(failed_robots)
        ax2.text(0.5, 0.78, failed_text, fontsize=12, fontweight='bold', ha='center', va='center', 
                bbox=dict(boxstyle="round,pad=0.5", facecolor='lightcoral', alpha=0.9))
        y_position = 0.68
    
    algo_text = f"YOUR ALGORITHM:\n• BFS shortest path\n• Direct path check\n• Single station routing\n• Multi-station BFS\n• Capacity constraints\n• Manhattan distance"
    ax2.text(0.1, y_position, algo_text, fontsize=11, va='top', 
             bbox=dict(boxstyle="round,pad=0.5", facecolor='lightyellow', alpha=0.8))
    
    info_text = f"Grid: {grid_size}x{grid_size}\nCapacity: {capacity}\nTarget: {target}\nStations: {len(all_stations)}\nRobots: {len(robot_names)}"
    ax2.text(0.6, y_position, info_text, fontsize=11, va='top', 
             bbox=dict(boxstyle="round,pad=0.5", facecolor='lightcoral', alpha=0.8))
    
    path_text = "ROBOT PATHS:\n" + "\n".join(path_details)
    ax2.text(0.1, 0.4, path_text, fontsize=9, va='top', 
             bbox=dict(boxstyle="round,pad=0.5", facecolor='lightgreen', alpha=0.7))
    
    station_text = "CHARGING STATIONS:\n" + "\n".join([f"{s[0]}: {s[1:]}" for s in all_stations])
    ax2.text(0.6, 0.4, station_text, fontsize=9, va='top', 
             bbox=dict(boxstyle="round,pad=0.5", facecolor='lightblue', alpha=0.7))
    
    handles, labels = ax1.get_legend_handles_labels()
    if handles:
        ax1.legend(handles, labels, loc='upper right', fontsize=9, framealpha=0.9)
    
    plt.tight_layout()
    plt.show()
    
    print(f"\n{'='*60}")
    print(f"ROW {row_number} - FINAL SUMMARY")
    print(f"{'='*60}")
    print(f"Successful robots: {successful_robots}/{len(robot_names)}")
    if failed_robots:
        print(f"Failed robots: {', '.join(failed_robots)}")
    for detail in path_details:
        print(f"  {detail}")

def main(fileName):
    """Main function with interactive menu"""
    try:
        df = pd.read_csv(fileName)
        print("Dataset loaded successfully!")
        
    except FileNotFoundError:
        print(f"Error: File '{fileName}' not found!")
        return
    except Exception as e:
        print(f"Error loading dataset: {e}")
        return
    
    while True:
        print(f"\n{'='*60}")
        print("YOUR ALGORITHM ROBOT PATH VISUALIZATION SYSTEM")
        print(f"{'='*60}")
        print("1. Visualize specific row")
        print("2. Show dataset summary")
        print("3. Exit")
        
        choice = input("Enter your choice (1-3): ").strip()
        
        if choice == '1':
            try:
                row_number = int(input("Enter row number to visualize: "))
                grid_size = int(input("Enter grid size (e.g., 5): "))
                
                if row_number not in df['S.No'].values:
                    print(f"Row {row_number} not found in dataset!")
                    continue
                
                row_data = df[df['S.No'] == row_number].iloc[0]
                visualize_smart_robot_paths(row_data, grid_size, row_number)
                
                continue_option = input("\nPress Enter to continue or 'q' to quit: ").strip().lower()
                if continue_option == 'q':
                    break
                    
            except ValueError:
                print("Please enter valid numbers!")
            except Exception as e:
                print(f"Error during visualization: {e}")
        
        elif choice == '2':
            show_dataset_summary(df)
        
        elif choice == '3':
            print("Thank you for using Your Algorithm Robot Path Visualization System!")
            break
        
        else:
            print("Invalid choice! Please enter 1, 2, or 3.")

if __name__ == "__main__":
    filename = input("Enter the dataset filename which you want to visualize: ").strip()
    
    if filename == "":
        print("No filename provided. Exiting.")
        exit(0)
    
    if not os.path.exists(filename):
        print(f"Error: File '{filename}' not found!")
        print("Please check the filename and try again.")
        exit(1)
    
    print(f"Visualizing dataset from: {filename}")
    main(filename)