import pandas as pd
import matplotlib.pyplot as plt
import os

# INPUT FILES
before_csv = "samao_simulation_output.csv"
after_csv = "simulation_output.csv"

# Load CSVs
before_df = pd.read_csv(before_csv)
after_df = pd.read_csv(after_csv)

# Convert numeric-looking columns
before_df = before_df.apply(pd.to_numeric, errors='ignore')
after_df = after_df.apply(pd.to_numeric, errors='ignore')

# Detect common columns
common_cols = list(set(before_df.columns).intersection(after_df.columns))

# Exclude categorical or ID-like columns
exclude = ["vehicleid", "vehicle_id", "id", "currentserver", "server", "type", "category"]

metrics = []
for col in common_cols:
    if col.lower() not in exclude:
        if pd.api.types.is_numeric_dtype(before_df[col]) and pd.api.types.is_numeric_dtype(after_df[col]):
            metrics.append(col)

print("\nMetrics selected:", metrics)

# ============
# POINT SAMPLING
# ============
N = 50  # number of points to show in graph

before_sample = before_df.sample(n=min(N, len(before_df)), random_state=42).sort_index()
after_sample = after_df.sample(n=min(N, len(after_df)), random_state=42).sort_index()

# Create folder for plots
os.makedirs("plots", exist_ok=True)

# Plotting
for metric in metrics:
    try:
        plt.figure(figsize=(10, 5))

        plt.plot(
            range(len(before_sample)),
            before_sample[metric],
            label="Before",
            linewidth=2,
            linestyle='--'
        )

        plt.plot(
            range(len(after_sample)),
            after_sample[metric],
            label="After",
            linewidth=2
        )

        plt.title(f"Before vs After Comparison (Sampled): {metric}")
        plt.xlabel("Sample Index")
        plt.ylabel(metric)
        plt.grid(True)
        plt.legend()

        plt.savefig(f"plots/{metric}_comparison.png", dpi=300, bbox_inches="tight")
        plt.close()

        print(f"Graph generated for metric: {metric}")

    except Exception as e:
        print(f"Skipping metric {metric} due to error: {e}")

print("\nAll graphs created successfully in the 'plots/' folder.")
