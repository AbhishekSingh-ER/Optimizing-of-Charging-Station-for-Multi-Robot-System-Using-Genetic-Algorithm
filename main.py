from time import time
import os
from csv_processor import process_dataset
from user_input import get_user_input

def main():
    input_file, output_file, max_stations, generations = get_user_input()
    input_folder = "Input_Dataset"
    output_folder = "Output_Dataset"
    
    if not os.path.exists(output_folder):
        os.makedirs(output_folder)
    
    input_csv = os.path.join(input_folder, input_file)
    output_csv = os.path.join(output_folder, output_file)
    
    print("Starting optimization with:")
    print("Input file:", input_csv)
    print("Output file:", output_csv)
    print("Max stations:", max_stations)
    print("Generations:", generations)
    print("Note: Early termination will only occur after at least 800 generations")
    print()
    
    start_time = time()
    process_dataset(input_csv, output_csv, max_stations, generations)
    end_time = time()
    
    total_time = end_time - start_time
    print("Total execution time:", round(total_time, 2), "seconds")
    print("\nTotal execution time:", round(total_time, 2)//60, "minutes")

if __name__ == "__main__":
    main()