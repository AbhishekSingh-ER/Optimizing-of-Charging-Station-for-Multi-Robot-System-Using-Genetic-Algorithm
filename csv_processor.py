import csv
from time import time
from utils.data_utils import detect_grid_size, detect_columns
from ga_planner import ImprovedGridGAPlanner

def process_dataset(input_csv, output_csv, max_stations, generations):
    with open(input_csv, 'r') as f:
        reader = csv.reader(f)
        header = next(reader)
        rows = []
        for row in reader:
            rows.append(row)
    
    col_info = detect_columns(header)
    results = []
    total_generations_used = 0
    total_start_time = time()
    
    for i, row in enumerate(rows):
        print("\n--- Processing Row", i+1, "/", len(rows), "---")
        
        robots = []
        for pair in col_info['robot_pairs']:
            x_idx = pair[0]
            y_idx = pair[1]
            try:
                x = float(row[x_idx])
                y = float(row[y_idx])
                robots.append((x, y))
            except:
                continue
        
        target_x = float(row[col_info['target_x_idx']])
        target_y = float(row[col_info['target_y_idx']])
        target = (target_x, target_y)
        capacity = float(row[col_info['capacity_idx']])
        
        grid_size = detect_grid_size(robots, target)
        
        pop_size = 400
        gens = generations
        
        if grid_size > 35:
            pop_size > 1000
            gens = max(generations, 3000)
        if grid_size > 25:
            pop_size = 800
            gens = max(generations, 2000)
        elif grid_size > 20:
            pop_size = 600
            gens = max(generations, 100)
        
        print("Grid Size:", grid_size)
        print("Robots:", len(robots))
        print("Capacity:", capacity)
        print("GA Parameters -> Pop:", pop_size, "Max Stations:", max_stations, "Generations:", gens)
        

        ga = ImprovedGridGAPlanner(
            grid_size=grid_size,
            max_stations=max_stations,
            pop_size=pop_size,
            generations=gens,
            mutation_rate=0.05
        )
        
        # Run GA 
        start_time = time()
        result = ga.run(robots, target, capacity)
        end_time = time()
        
        results.append(result)
        total_generations_used += result['generations_used']
        
        early_stop_info = ""
        if result['generations_used'] < gens:
            early_stop_info = " (Early stop at generation " + str(result['generations_used']) + ")"
        
        print(
            "Result:", result['stations_count'],
            "stations, Success:", result['success'],
            "Time:", round(end_time - start_time, 2), "seconds",
            early_stop_info
        )
    
    total_end_time = time()
    
    # Create output CSV 
    with open(output_csv, 'w', newline='') as f:
        writer = csv.writer(f)
        new_header = ['S.No']
        
        max_robots = 0
        for row in rows:
            robot_count = 0
            i = 1
            while True:
                x_col = "R" + str(i) + "_x"
                if x_col in header:
                    idx = header.index(x_col)
                    if idx < len(row) and row[idx]:
                        robot_count += 1
                        i += 1
                    else:
                        break
                else:
                    break
            if robot_count > max_robots:
                max_robots = robot_count
        
        for i in range(1, max_robots + 1):
            new_header.append("R" + str(i) + "_x")
            new_header.append("R" + str(i) + "_y")
        
        new_header.append("Capacity")
        new_header.append("Target_x")
        new_header.append("Target_y")
        new_header.append("StationCount")
        
        for i in range(1, max_stations + 1):
            new_header.append("Station_" + str(i) + "_x")
            new_header.append("Station_" + str(i) + "_y")
        
        writer.writerow(new_header)
        
        for i, row in enumerate(rows):
            result = results[i]
            stations = result['stations']
            station_count = len(stations)
            new_row = []
            
            if 'S.No' in header:
                s_no_idx = header.index('S.No')
            else:
                s_no_idx = 0
                
            if s_no_idx < len(row):
                new_row.append(row[s_no_idx])
            else:
                new_row.append(i + 1)
            
            for robot_idx in range(1, max_robots + 1):
                x_col = "R" + str(robot_idx) + "_x"
                y_col = "R" + str(robot_idx) + "_y"
                
                if x_col in header and y_col in header:
                    x_idx = header.index(x_col)
                    y_idx = header.index(y_col)
                    
                    if x_idx < len(row):
                        new_row.append(row[x_idx])
                    else:
                        new_row.append('')
                        
                    if y_idx < len(row):
                        new_row.append(row[y_idx])
                    else:
                        new_row.append('')
                else:
                    new_row.append('')
                    new_row.append('')
            
            new_row.append(row[col_info['capacity_idx']])
            new_row.append(row[col_info['target_x_idx']])
            new_row.append(row[col_info['target_y_idx']])
            new_row.append(station_count)
            
            for station_idx in range(1, max_stations + 1):
                if station_idx <= station_count:
                    station = stations[station_idx - 1]
                    new_row.append(station[0])
                    new_row.append(station[1])
                else:
                    new_row.append('')
                    new_row.append('')
            
            writer.writerow(new_row)
    
    print("Processing complete!")
    print("Results saved to:", output_csv)
    print("Total rows processed:", len(rows))
    
    station_counts = []
    for result in results:
        station_counts.append(len(result['stations']))
    
    print("Maximum stations used:", max(station_counts))
    print("Average stations used:", sum(station_counts) / len(station_counts))
    
    successful_rows = 0
    for result in results:
        if result['success']:
            successful_rows += 1
    
    print("Successful configurations:", successful_rows, "/", len(rows))
    avg_generations_used = total_generations_used / len(rows)
    print("Average generations used:", avg_generations_used)
    print("Optimization completed in", round(total_end_time - total_start_time, 2), "seconds")