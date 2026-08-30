import csv
import matplotlib.pyplot as plt

BG_COLOR = "#ffffff"
COLOR_1 = "#fab940"
COLOR_2 = "#c2286b"
COLOR_3 = "#25104d"
COLOR_4 = "#4b8fbc"
NUM_PTS = 30

def load_data():
    param = []
    iter = []
    err = []

    with open("src/graph_slam/experiments/icp_e3.csv", mode="r") as f:
        reader = csv.reader(f, delimiter=";")
        next(reader)

        for row in reader:
            param.append(int(row[0]))
            iter.append(int(row[1]))
            err.append(float(row[2]))

    param = param[:NUM_PTS]
    iter = iter[:NUM_PTS]
    err = err[:NUM_PTS]

    return param, iter, err

def make_plot(data: list, param:list, label: str, title: str, color: str):

    plt.plot(param, data, label=label, color=color)
    plt.fill_between(param, data, 0, color=color, alpha=0.2)

    plt.ylabel(label)
    plt.xlabel("huber kernel δ")
    
    plt.title(title)
    plt.legend()

    plt.savefig(f"resources/figures/icp/{title}_ICP_E3.png")
    plt.show()

def make_combined_plot(iter: list, err: list, param: list):
    fig, ax1 = plt.subplots()

    ax1.set_xlabel("huber kernel δ")
    ax1.set_ylabel("RMSE [m]")
    ax1.plot(param, err, color=COLOR_2, label="RMSE [m]")
    ax1.fill_between(param, err, 0, color=COLOR_2, alpha=0.2)
    ax1.tick_params(axis="y", labelcolor=COLOR_2)

    ax2 = ax1.twinx()

    ax2.set_ylabel("iterations [#]")
    ax2.plot(param, iter, color=COLOR_1, label="iterations [#]")
    ax2.fill_between(param, iter, 0, color=COLOR_1, alpha=0.2)
    ax2.tick_params(axis="y", labelcolor=COLOR_1)

    handles1, labels1 = ax1.get_legend_handles_labels()
    handles2, labels2 = ax2.get_legend_handles_labels()

    fig.tight_layout()
    ax1.legend(handles1 + handles2, labels1 + labels2, loc="upper right")

    plt.savefig(f"resources/figures/icp/Huber Convergence_ICP_E3.png")
    plt.show()

def main():
    param, iter, err = load_data()

    make_plot(iter, param, "iterations [#]", r"Iterations for Convergence: varied Huber δ", COLOR_1)
    make_plot(err, param, "RMSE [m]", r"Error at Convergence: varied Huber δ", COLOR_2)
    make_combined_plot(iter, err, param)

    return 0

if __name__ == "__main__":
    main()