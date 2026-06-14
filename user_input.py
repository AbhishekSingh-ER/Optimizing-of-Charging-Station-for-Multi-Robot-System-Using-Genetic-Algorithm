def get_user_input():
    print("***** Improved Grid GA Planner *****")
    print("This program optimizes charging station placement using Genetic Algorithm")
    print()
    
    input_csv = input("Enter input CSV file name : ").strip()
    if input_csv == "":
        print("Input file name cannot be empty.")
        input_csv = input("Enter input CSV file name again: ").strip()
    
    output_csv = input("Enter output CSV file name : ").strip()
    if output_csv == "":
        output_csv = "optimized_stations_output.csv"
        print("Using default output file:", output_csv)
    
    while True:
        try:
            max_stations = int(input("Enter maximum number of stations (default 20): ").strip() or "20")
            if max_stations > 0:
                break
            else:
                print("Please enter a positive integer.")
        except ValueError:
            print("Please enter a valid integer.")
    
    while True:
        try:
            generations = int(input("Enter number of generations (default 1000): ").strip() or "1000")
            if generations > 0:
                break
            else:
                print("Please enter a positive integer.")
        except ValueError:
            print("Please enter a valid integer.")
    
    return input_csv, output_csv, max_stations, generations