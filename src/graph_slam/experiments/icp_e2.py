import matplotlib.pyplot as plt
import numpy as np
import seaborn as sns

BG_COLOR = "#ffffff"
COLOR_1 = "#fab940"
COLOR_2 = "#c2286b"
COLOR_3 = "#25104d"
COLOR_4 = "#4b8fbc"

def main():

    pt2pt_iters = np.array([4, 50, 50, 6, 3, 50, 50, 50, 50, 50])
    pt2pt_ls_iters = np.array([15, 50, 50, 24, 19, 50, 50, 19, 20, 50])
    pt2pl_iters = np.array([50, 50, 50, 50, 50, 50, 50, 14, 50, 50])
    pt2pt_huber_iters = np.array([20, 50, 50, 50, 22, 50, 50, 50, 50, 50])
    pt2pt_err = np.array([3.8e-15, 2.8, 2.7, 6.2e-15, 4.7e-15, 2.8, 2.8, 2.8, 2.8, 2.8])
    pt2pt_ls_err = np.array([5.8e-06, 4.7, 4.7, 3.2e-05, 3.2e-05, 2.3, 2.9, 3.2e-05, 3.2e-05, 2.9])
    pt2pl_err = np.array([1.7, 2.4, 3, 2.4, 2.4, 2.4, 1.5, 1.3e-09, 2.4, 2.4])
    pt2pt_huber_err = np.array([4.5e-05, 32, 61, 48, 3.2e-05, 36, 2.9, 2.9, 26, 2.9])

    sns.displot(x=pt2pt_err, kind="kde", fill=True, color=COLOR_1, clip=(0, np.max(pt2pt_err))).set(title="Point to Point: SVD", xlabel="RMSE [m]")
    plt.tight_layout()
    sns.displot(x=pt2pt_ls_err, kind="kde", fill=True, color=COLOR_2, clip=(0, np.max(pt2pt_ls_err))).set(title="Point to Point: LS", xlabel="RMSE [m]")
    plt.tight_layout()
    sns.displot(x=pt2pl_err, kind="kde", fill=True, color=COLOR_3, clip=(0, np.max(pt2pl_err))).set(title="Point to Plane: LS", xlabel="RMSE [m]")
    plt.tight_layout()
    sns.displot(x=pt2pt_huber_err, kind="kde", fill=True, color=COLOR_4, clip=(0, np.max(pt2pt_huber_err))).set(title="Point to Point: LS Huber", xlabel="RMSE [m]")
    plt.tight_layout()
    plt.show()

    sns.displot(x=pt2pt_iters, kind="kde", fill=True, color=COLOR_1, clip=(0, 50)).set(title="Point to Point: SVD", xlabel="iterations [#]")
    plt.tight_layout()
    sns.displot(x=pt2pt_ls_iters, kind="kde", fill=True, color=COLOR_2, clip=(0, 50)).set(title="Point to Point: LS", xlabel="iterations [#]")
    plt.tight_layout()
    sns.displot(x=pt2pl_iters, kind="kde", fill=True, color=COLOR_3, clip=(0, 50)).set(title="Point to Plane: LS", xlabel="iterations [#]")
    plt.tight_layout()
    sns.displot(x=pt2pt_huber_iters, kind="kde", fill=True, color=COLOR_4, clip=(0, 50)).set(title="Point to Point: LS Huber", xlabel="iterations [#]")
    plt.tight_layout()
    plt.show()

    sns.kdeplot(x=pt2pt_iters, fill=True, color=COLOR_1, label="pt2pt", clip=(0, 50))
    sns.kdeplot(x=pt2pt_ls_iters, fill=True, color=COLOR_2, label="pt2pt_ls", clip=(0, 50))
    sns.kdeplot(x=pt2pl_iters, fill=True, color=COLOR_3, label="pt2plane", clip=(0, 50))
    sns.kdeplot(x=pt2pt_huber_iters, fill=True, color=COLOR_4, label="pt2pt_ls huber", clip=(0, 50))
    plt.axvline(50, color="black", linestyle="--", label="max iters: 50")
    plt.title("# Iterations for Convergence")
    plt.xlabel("iterations [#]")
    plt.legend(loc="upper left")
    plt.show()

    sns.kdeplot(x=pt2pt_err, fill=True, color=COLOR_1, label="pt2pt", clip=(0, 65))
    sns.kdeplot(x=pt2pt_ls_err, fill=True, color=COLOR_2, label="pt2pt_ls", clip=(0, 65))
    sns.kdeplot(x=pt2pl_err, fill=True, color=COLOR_3, label="pt2plane", clip=(0, 65))
    sns.kdeplot(x=pt2pt_huber_err, fill=True, color=COLOR_4, label="pt2pt_ls huber", clip=(0, 65))
    plt.title("ICP RMSE")
    plt.xlabel("RMSE [m]")
    plt.legend()
    plt.show()

if __name__ == "__main__":
    main()