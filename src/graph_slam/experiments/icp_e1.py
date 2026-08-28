import matplotlib.pyplot as plt
import csv

BG_COLOR = "#ffffff"
COLOR_1 = "#fab940"
COLOR_2 = "#c2286b"
COLOR_3 = "#25104d"
NUM_PTS = 15

def extract_iters_err(data: list, count: int):
    """
        extract iterations and error from loaded csv data
    """
    iters = [int(row[1]) for row in data]
    err = [float(row[2]) for row in data]
    iters = iters[:count]
    err = err[:count]

    return iters, err

def make_plot(data: list, title: str, color: str, label: str):
    """
        make a pretty plot from provided data list and title\n
        assumes col 1 as iterations, col 2 as error
    """
    iters, err = extract_iters_err(data, NUM_PTS)

    plt.plot(iters, err, label=label, color=color)

    ax = plt.gca()
    ax.set_facecolor(BG_COLOR)

    plt.xlabel("Iteration [#]")
    plt.ylabel("RMSE [m]")

    plt.legend()
    plt.title(title)
    # plt.savefig(f"{title}_ICP_E1.png")
    plt.show()

def make_combined_plot(pt2pt: list, pt2pt_ls: list, pt2plane: list, title: str):
    """
        make a combined pretty plot from provided data list and title\n
        assumes col 1 as iterations, col 2 as error
    """
    iters1, err1 = extract_iters_err(pt2pt, NUM_PTS)
    iters2, err2 = extract_iters_err(pt2pt_ls, NUM_PTS)
    iters3, err3 = extract_iters_err(pt2plane, NUM_PTS)

    plt.plot(iters1, err1, label="pt2pt", color=COLOR_1)
    plt.plot(iters2, err2, label="pt2pt_ls", color=COLOR_2)
    plt.plot(iters3, err3, label="pt2plane", color=COLOR_3)

    ax = plt.gca()
    ax.set_facecolor(BG_COLOR)

    plt.xlabel("Iteration [#]")
    plt.ylabel("RMSE [m]")

    plt.title(title)
    plt.legend()
    # plt.savefig(f"{title}_ICP_E1.png")
    plt.show()

def load_data(file_name):
    """
        load data from csv for the three major icp modes
    """
    pt2pt_results = []
    pt2pt_ls_results = []
    pt2plane_results = []

    # read all files, insert data appropriately

    with open(file_name, mode='r') as f:
        reader = csv.reader(f, delimiter=";")
        next(reader)

        for row in reader:
            if row[0] == "pt2pt":
                pt2pt_results.append(row)
            elif row[0] == "pt2pt_ls":
                pt2pt_ls_results.append(row)
            elif row[0] == "pt2plane":
                pt2plane_results.append(row)

    return pt2pt_results, pt2pt_ls_results, pt2plane_results

def main ():
    file_name = "src/graph_slam/experiments/icp_e1.csv"

    pt2pt, pt2pt_ls, pt2plane = load_data(file_name)
    
    make_plot(pt2pt, "Point to Point with closed-form SVD", label="pt2pt", color=COLOR_1)
    make_plot(pt2pt_ls, "Point to Point with Least Squares", label="pt2pt_ls", color=COLOR_2)
    make_plot(pt2plane, "Point to Plane with Least Squares", label="pt2plane", color=COLOR_3)

    make_combined_plot(pt2pt, pt2pt_ls, pt2plane, "Comparison of various ICP Modes")

if __name__ == "__main__":
    main()