#!/usr/bin/env python3
import os
import pandas as pd
import matplotlib
matplotlib.use('Agg')  # Headless backend for remote SSH
import matplotlib.pyplot as plt
import seaborn as sns

def main():
    csv_path = os.path.expanduser('~/mq3_calibration_data.csv')

    if not os.path.exists(csv_path):
        print(f"Error: {csv_path} not found!")
        return

    df = pd.read_csv(csv_path)
    
    # ---------------------------------------------------------
    # 1. CALCULATE SENSITIVITY 
    # ---------------------------------------------------------
    VCC = 3.3     
    RL = 1.0      
    df['Rg'] = RL * ((VCC - df['Gas_Voltage']) / (df['Gas_Voltage'] + 1e-6))

    # Baseline using the first 10 seconds of air exposure
    air_baseline_df = df[df['Timestamp_Seconds'] <= 10.0]
    Ra = air_baseline_df['Rg'].mean() if not air_baseline_df.empty else df['Rg'].iloc[0]

    df['Sensitivity_Percentage'] = ((Ra - df['Rg']) / Ra) * 100
    df['Sensitivity_Percentage'] = df['Sensitivity_Percentage'].clip(lower=0)

    sns.set_theme(style="whitegrid")

    # ---------------------------------------------------------
    # 2. RENDER THE MAIN LINE GRAPH
    # ---------------------------------------------------------
    plt.figure(figsize=(9, 5))
    sns.lineplot(x='Timestamp_Seconds', y='Sensitivity_Percentage', data=df, color='#1f77b4', linewidth=2)
    plt.title('MQ3 Gas Sensor Dynamic Response Profile', fontsize=14, fontweight='bold', pad=15)
    plt.xlabel('Time Elapsed (Seconds)', fontsize=12, fontweight='semibold')
    plt.ylabel('Sensor Response Sensitivity, S (%)', fontsize=12, fontweight='semibold')
    plt.ylim(0, df['Sensitivity_Percentage'].max() * 1.1)
    plt.tight_layout()
    
    line_graph_path = os.path.expanduser('~/mq3_line_graph.png')
    plt.savefig(line_graph_path, dpi=300)
    plt.close() 
    print(f"Saved: {line_graph_path}")

    # ---------------------------------------------------------
    # 3. AUTOMATIC CYCLE EXTRACTION LOGIC
    # ---------------------------------------------------------
    # CORRECTED: Using your exact physical injection windows
    cycles = [
        {"name": "Cycle 1", "start": 10.0, "end": 45.0},
        {"name": "Cycle 2", "start": 45.0, "end": 80.0},
        {"name": "Cycle 3", "start": 80.0, "end": 115.0}
    ]

    metrics = {"Cycle": [], "Peak Response (%)": [], "Response Time (s)": [], "Recovery Time (s)": []}

    for c in cycles:
        c_df = df[(df['Timestamp_Seconds'] >= c["start"]) & (df['Timestamp_Seconds'] < c["end"])]
        
        if not c_df.empty:
            peak_val = c_df['Sensitivity_Percentage'].max()
            peak_idx = c_df['Sensitivity_Percentage'].idxmax()
            peak_time = df.loc[peak_idx, 'Timestamp_Seconds']
            
            response_time = peak_time - c["start"]
            
            recovery_df = c_df[c_df['Timestamp_Seconds'] > peak_time]
            if not recovery_df.empty:
                min_recovery_idx = recovery_df['Sensitivity_Percentage'].idxmin()
                min_recovery_time = df.loc[min_recovery_idx, 'Timestamp_Seconds']
                recovery_time = min_recovery_time - peak_time
            else:
                recovery_time = 0

            metrics["Cycle"].append(c["name"])
            metrics["Peak Response (%)"].append(peak_val)
            metrics["Response Time (s)"].append(response_time)
            metrics["Recovery Time (s)"].append(recovery_time)

    metrics_df = pd.DataFrame(metrics)
    print("\n--- Extracted Cycle Data ---")
    print(metrics_df.to_string(index=False))
    print("----------------------------\n")

    # ---------------------------------------------------------
    # 4. HELPER FUNCTION: DRAW PURE BOXPLOT WITH MEDIAN & SD
    # ---------------------------------------------------------
    def plot_single_parameter(param_name, filename):
        plt.figure(figsize=(4, 5.5))
        
        # Calculate Statistics
        median_val = metrics_df[param_name].median()
        std_val = metrics_df[param_name].std()
        
        # Draw background boxplot (dots and legends are completely removed)
        sns.boxplot(y=param_name, data=metrics_df, color='#EAEAEA', width=0.4)
        
        # Dynamic Title with Statistics
        title_text = f'{param_name}\nMedian: {median_val:.2f} | SD: {std_val:.2f}'
        plt.title(title_text, fontsize=12, fontweight='bold', pad=15)
        plt.ylabel(param_name, fontsize=11, fontweight='semibold')
        
        plt.tight_layout()
        
        filepath = os.path.expanduser(f'~/{filename}')
        plt.savefig(filepath, dpi=300)
        plt.close()
        print(f"Saved: {filepath}")

    # ---------------------------------------------------------
    # 5. GENERATE THE STATISTICAL IMAGES
    # ---------------------------------------------------------
    plot_single_parameter("Peak Response (%)", "mq3_peak_response.png")
    plot_single_parameter("Response Time (s)", "mq3_response_time.png")
    plot_single_parameter("Recovery Time (s)", "mq3_recovery_time.png")

    print("\nAll 4 images generated successfully!")

if __name__ == '__main__':
    main()