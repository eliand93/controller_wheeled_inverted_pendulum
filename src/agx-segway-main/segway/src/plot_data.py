import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
import os

# Array of CSV filenames to process
csv_files = ['data.csv']

# Filter to only existing files
csv_files = [f for f in csv_files if os.path.exists(f)]

if len(csv_files) == 0:
    print("No data files found!")
    exit()

print(f"Found {len(csv_files)} data file(s)")

# Process each CSV file
for csv_file in csv_files:
    print(f"\nProcessing {csv_file}...")
    
    try:
        # Read the CSV file
        data = pd.read_csv(csv_file)
        
        # Convert to numpy arrays
        timestamps = data['timestamp'].to_numpy()
        pitch = data['pitch'].to_numpy()
        desired_pitch = data['desired_pitch'].to_numpy()
        yaw = data['yaw'].to_numpy()
        desired_yaw = data['desired_yaw'].to_numpy()
        
        # Calculate errors
        pitch_error = desired_pitch - pitch
        yaw_error = desired_yaw - yaw
        
        # Calculate mean errors
        mean_pitch_error = np.mean(np.abs(pitch_error))
        mean_yaw_error = np.mean(np.abs(yaw_error))
        
        # Create figure with 3 subplots
        fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(12, 10))
        fig.suptitle(f'Controller Performance - {csv_file}', fontsize=14, fontweight='bold')
        
        # Plot 1: Pitch
        ax1.plot(timestamps, pitch, label='Actual Pitch', linewidth=2)
        ax1.plot(timestamps, desired_pitch, label='Desired Pitch', 
                 linestyle='--', linewidth=2)
        ax1.set_xlabel('Time (s)')
        ax1.set_ylabel('Pitch (rad)')
        ax1.set_title(f'Pitch Controller (MAE: {mean_pitch_error:.2f} rad)')
        ax1.legend()
        ax1.grid(True)
        ax1.ticklabel_format(axis='y', style='scientific', scilimits=(-3,-3))
        
        # Plot 2: Yaw
        ax2.plot(timestamps, yaw, label='Actual Yaw', linewidth=2)
        ax2.plot(timestamps, desired_yaw, label='Desired Yaw', 
                 linestyle='--', linewidth=2)
        ax2.set_xlabel('Time (s)')
        ax2.set_ylabel('Yaw (rad)')
        ax2.set_title(f'Yaw Controller (MAE: {mean_yaw_error:.2f} rad)')
        ax2.legend()
        ax2.grid(True)
        ax2.ticklabel_format(axis='y', style='scientific', scilimits=(-3,-3))
        
        # Plot 3: Errors
        ax3.plot(timestamps, pitch_error, label=f'Pitch Error (MAE: {mean_pitch_error:.2f})', linewidth=2)
        ax3.plot(timestamps, yaw_error, label=f'Yaw Error (MAE: {mean_yaw_error:.2f})', linewidth=2)
        ax3.axhline(y=0, color='k', linestyle='-', linewidth=0.5)
        ax3.set_xlabel('Time (s)')
        ax3.set_ylabel('Error (rad)')
        ax3.set_title('Tracking Errors')
        ax3.legend()
        ax3.grid(True)
        ax3.ticklabel_format(axis='y', style='scientific', scilimits=(-3,-3))
        
        plt.tight_layout()
        plt.show()
        
        print(f"  MAE Pitch: {mean_pitch_error:.2f} rad, MAE Yaw: {mean_yaw_error:.2f} rad")
        
    except Exception as e:
        print(f"  Error processing {csv_file}: {e}")

print("\nDone!")