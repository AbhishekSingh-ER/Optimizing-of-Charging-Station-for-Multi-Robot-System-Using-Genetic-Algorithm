import csv
import random

def generate_robot_dataset(num_rows, grid_width, grid_height, num_robots, min_capacity, max_capacity, filename):
    
    header = ["S.No"]
    for i in range(1, num_robots + 1):
        header.append(f"R{i}_x")
        header.append(f"R{i}_y")
    header.append("Capacity")
    header.append("Target_x")
    header.append("Target_y")

    with open(filename, "w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(header) 

        for i in range(1, num_rows + 1):
            row = [i]
            used_positions = set() 

            for _ in range(num_robots):
                while True:
                    x = random.randint(0, grid_width - 1)
                    y = random.randint(0, grid_height - 1)
                    if (x, y) not in used_positions:
                        used_positions.add((x, y))
                        row.extend([x, y])
                        break

            row.append(random.randint(min_capacity, max_capacity))

            while True:
                tx = random.randint(0, grid_width - 1)
                ty = random.randint(0, grid_height - 1)
                if (tx, ty) not in used_positions:
                    row.extend([tx, ty])
                    break

            writer.writerow(row)

    print(f"✅ File '{filename}' created with {num_rows} rows and {num_robots} robots per row.")
    print(f"✅ Grid size: {grid_width} x {grid_height}")


if __name__ == "__main__":
    num_samples = int(input("Enter number of samples (rows): "))
    
    grid_width = int(input("Enter grid width (x-axis size): "))
    grid_height = int(input("Enter grid height (y-axis size): "))
    
    num_robots = int(input("Enter number of robots: "))
    min_cap    = int(input("Enter min capacity: "))
    max_cap    = int(input("Enter max capacity: "))
    fileName   = input("Enter output filename (with .csv extension): ")

    generate_robot_dataset(num_samples, grid_width, grid_height, num_robots, min_cap, max_cap, fileName)