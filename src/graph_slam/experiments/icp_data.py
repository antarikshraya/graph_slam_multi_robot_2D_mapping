import matplotlib.pyplot as plt
import numpy as np

BG_COLOR = "#ffffff"
COLOR_1 = "#fab940"
COLOR_2 = "#c2286b"
COLOR_3 = "#25104d"
COLOR_4 = "#4b8fbc"
NUM_PTS = 30

def main():

    """
        Using Igor B's code for scan and moved data
    """

    angle = np.pi / 4
    R_true = np.array(
        [[np.cos(angle), -np.sin(angle)], 
        [np.sin(angle),  np.cos(angle)]]
    )
    t_true = np.array([[-2], [5]])

    # Generate data as a list of 2d points
    num_points = 30
    scan = np.zeros((2, num_points))
    scan[0, :] = range(0, num_points)
    scan[1, :] = 0.2 * scan[0, :] * np.sin(0.5 * scan[0, :]) 
    # Move the data
    moved = R_true.dot(scan) + t_true

    """
        End of copied code
    """

    plt.plot(scan[0], scan[1], color=COLOR_1, label="scan", linestyle="dotted", marker="o")
    plt.plot(moved[0], moved[1], color=COLOR_2, label="moved", linestyle="dotted", marker="o")
    ax = plt.gca()
    ax.set_axis_off()
    plt.legend()
    plt.savefig(f"resources/figures/icp/ICP data.png")
    plt.show()

if __name__ == "__main__":
    main()