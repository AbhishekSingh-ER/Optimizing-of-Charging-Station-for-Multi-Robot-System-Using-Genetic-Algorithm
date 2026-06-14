import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
import networkx as nx
import os
from math import inf
from itertools import combinations
from collections import deque


def create_grid_graph(grid_size):

    G = nx.Graph()
    
    # Add all grid nodes
    for x in range(grid_size + 1):
        for y in range(grid_size + 1):
            G.add_node((x, y))
    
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

def manhattan_distance(point1, point2):
    return abs(point1[0] - point2[0]) + abs(point1[1] - point2[1])

def build_charging_network(robot_pos, target_pos, stations, capacity):
    
    all_points = [robot_pos] + [station[1:] for station in stations] + [target_pos]
    point_names = ['Robot'] + [station[0] for station in stations] + ['Target']
    
    network = nx.Graph()
    
    for i, (point, name) in enumerate(zip(all_points, point_names)):
        network.add_node(i, pos=point, name=name)
    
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
    
    network, all_points, point_names = build_charging_network(start, target, all_stations, capacity)
    
    try:
        path_indices = nx.shortest_path(network, source=0, target=len(all_points)-1)
        
        complete_path = [start]
        total_steps = 0
        stations_used = []
        
        for k in range(len(path_indices) - 1):
            current_idx = path_indices[k]
            next_idx = path_indices[k + 1]
            
            current_point = all_points[current_idx]
            next_point = all_points[next_idx]
            
            try:
                segment_path = nx.shortest_path(G, source=current_point, target=next_point, weight='weight')
                segment_steps = len(segment_path) - 1
                
                if k > 0:
                    complete_path.extend(segment_path[1:])
                else:
                    complete_path.extend(segment_path)
                
                total_steps += segment_steps
                
                if 0 < next_idx < len(all_points) - 1:
                    stations_used.append(point_names[next_idx])
                    
            except nx.NetworkXNoPath:
                return [], 0, "No path in grid", False
        
        if stations_used:
            path_type = f"Via {'→'.join(stations_used)}"
        else:
            path_type = "Direct"
            
        return complete_path, total_steps, path_type, True
        
    except nx.NetworkXNoPath:
        return [], 0, "No path in charging network", False

def find_comprehensive_robot_path(G, start, target, all_stations, capacity):
    start = (round(start[0]), round(start[1]))
    target = (round(target[0]), round(target[1]))
    
    try:
        direct_path = nx.shortest_path(G, source=start, target=target, weight='weight')
        direct_steps = len(direct_path) - 1
        if direct_steps <= capacity:
            return direct_path, direct_steps, "Direct", True
    except nx.NetworkXNoPath:
        pass
   
    path, steps, path_type, success = find_path_through_charging_network(G, start, target, all_stations, capacity)
    if success:
        return path, steps, path_type, success

    path, steps, path_type, success = find_path_bfs_unlimited(G, start, target, all_stations, capacity)
    if success:
        return path, steps, path_type, success
 
    station_positions = [station[1:] for station in all_stations]

    for num_stations in range(1, min(len(station_positions) + 1, 8)):
        
        for station_indices in combinations(range(len(station_positions)), num_stations):
            
            from itertools import permutations
            for station_order in permutations(station_indices):
                point_sequence = [start]
                station_names_used = []
                
                for station_idx in station_order:
                    point_sequence.append(station_positions[station_idx])
                    station_names_used.append(all_stations[station_idx][0])
                
                point_sequence.append(target)

                valid_sequence = True
                full_path = [start]
                total_steps = 0
                
                for i in range(len(point_sequence) - 1):
                    try:
                        segment_path = nx.shortest_path(G, source=point_sequence[i], target=point_sequence[i+1], weight='weight')
                        segment_steps = len(segment_path) - 1
                        
                        if segment_steps <= capacity:
                        
                            full_path.extend(segment_path[1:])
                            total_steps += segment_steps
                        else:
                            valid_sequence = False
                            break
                    except nx.NetworkXNoPath:
                        valid_sequence = False
                        break
                
                if valid_sequence:
                    if station_names_used:
                        station_names = "→".join(station_names_used)
                        return full_path, total_steps, f"Via {station_names}→Target", True
                    else:
                        return full_path, total_steps, "Direct", True
    
    return [], 0, "Cannot reach target", False

def find_path_bfs_unlimited(G, start, target, all_stations, capacity):

    start = (round(start[0]), round(start[1]))
    target = (round(target[0]), round(target[1]))
    station_positions = [station[1:] for station in all_stations]
    station_names = [station[0] for station in all_stations]

    queue = deque()
    visited = set()
    
    queue.append((start, [start], [], 0))
    visited.add(start)
    
    while queue:
        current_pos, current_path, stations_used, total_steps = queue.popleft()

        try:
            target_path = nx.shortest_path(G, source=current_pos, target=target, weight='weight')
            target_steps = len(target_path) - 1
            if target_steps <= capacity:
                full_path = current_path + target_path[1:]
                final_steps = total_steps + target_steps
                if stations_used:
                    path_type = f"Via {'→'.join(stations_used)}→Target"
                else:
                    path_type = "Direct"
                return full_path, final_steps, path_type, True
        except nx.NetworkXNoPath:
            pass

        for i, station_pos in enumerate(station_positions):
            if station_pos not in visited:
                try:
                    station_path = nx.shortest_path(G, source=current_pos, target=station_pos, weight='weight')
                    station_steps = len(station_path) - 1
                    
                    if station_steps <= capacity:
                        new_path = current_path + station_path[1:]
                        new_stations = stations_used + [station_names[i]]
                        new_steps = total_steps + station_steps
                        
                        queue.append((station_pos, new_path, new_stations, new_steps))
                        visited.add(station_pos)
                except nx.NetworkXNoPath:
                    continue
    
    return [], 0, "No path found with BFS", False

def get_robot_positions(row_data):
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

    if 'StationCount' in row_data.index and pd.notna(row_data['StationCount']):
        return int(row_data['StationCount'])
    return None

def analyze_connectivity(robot_pos, target_pos, stations, capacity):

    all_points = [robot_pos] + [s[1:] for s in stations] + [target_pos]
    connectivity = {}
    
    for i, point1 in enumerate(all_points):
        for j, point2 in enumerate(all_points):
            if i != j:
                dist = manhattan_distance(point1, point2)
                connectivity[(i, j)] = dist <= capacity
    
    return connectivity

def show_dataset_summary(df):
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
                
                network, _, _ = build_charging_network(robot_pos, target, 
                                                    [('S'+str(k+1), stations[k][0], stations[k][1]) 
                                                     for k in range(len(stations))], capacity)
                try:
                    nx.shortest_path(network, source=0, target=len(stations)+1)
                    reachable_count += 1
                except nx.NetworkXNoPath:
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
    """Improved visualization with better path finding"""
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
    
    print(f"\n{'='*30}")
    print(f"ROW {row_number} - IMPROVED PATH ANALYSIS")
    print(f"{'='*30}")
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
        
        path, steps, path_type, success = find_comprehensive_robot_path(G, start_pos, target, all_stations, capacity)
        
        if success:
            ax1.plot(start_pos[0], start_pos[1], 'o', color=color, markersize=16, markeredgecolor='black', markeredgewidth=2, zorder=90)
            ax1.text(start_pos[0] + 0.2, start_pos[1] + 0.2, robot, fontweight='bold', fontsize=12, zorder=91, 
                    bbox=dict(boxstyle="round,pad=0.3", facecolor=color, alpha=0.7))
            successful_robots += 1
        else:
            ax1.plot(start_pos[0], start_pos[1], 'X', color='red', markersize=20, markeredgecolor='darkred', markeredgewidth=3, zorder=90)
            ax1.text(start_pos[0] + 0.2, start_pos[1] + 0.2, f"{robot} (FAILED)", fontweight='bold', fontsize=12, zorder=91, 
                    bbox=dict(boxstyle="round,pad=0.3", facecolor='red', alpha=0.7))
            failed_robots.append(robot)
        
        if path and len(path) > 1 and success:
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
        
        status = "✓" if success else "✗"
        path_details.append(f"{status} {robot}: {path_type} ({steps} steps)")
        print(f"Result: {path_type} - {steps} total steps - {'SUCCESS' if success else 'FAILED'}")
    
    ax1.set_xlabel('X Coordinate', fontsize=12, fontweight='bold')
    ax1.set_ylabel('Y Coordinate', fontsize=12, fontweight='bold')
    ax1.set_title(f'ROW {row_number} - IMPROVED PATH FINDING\nCapacity: {capacity}', fontsize=14, fontweight='bold', pad=15)
    
    # INFORMATION PANEL
    ax2.axis('off')
    ax2.set_xlim(0, 1)
    ax2.set_ylim(0, 1)
    
    ax2.text(0.5, 0.95, f'ROW {row_number} - ANALYSIS', fontsize=16, fontweight='bold', ha='center', va='center', 
             bbox=dict(boxstyle="round,pad=0.5", facecolor='lightblue', alpha=0.9))
    
    success_rate = (successful_robots / len(robot_names)) * 100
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
    
    algo_text = f"IMPROVED STRATEGY:\n• Direct path\n• Charging network\n• BFS unlimited hops\n• Station permutations\n• Multi-hop support"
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
        print("IMPROVED ROBOT PATH VISUALIZATION SYSTEM")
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
            print("Thank you for using Improved Robot Path Visualization System!")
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