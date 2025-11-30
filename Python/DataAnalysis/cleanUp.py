import math
import numpy as np
import pandas as pd


class cleanUp:
    def __init__(self,
                 radius_m: float = 0.1,
                 omega0: float = 0.8,
                 center_x_m: float = 0.0,
                 center_y_mm: float = 632.494):
        """
        Parameters
        ----------
        radius_m : float
            Circle radius in meters (default 0.1 m -> 100 mm).
        center_x_m : float
            Circle center x in meters.
        center_y_mm : float
            Circle center y in millimeters (will be converted to meters).
        """
        self.radius = radius_m
        self.omega0 = omega0
        self.center_x = center_x_m
        self.center_y = center_y_mm / 1000.0  # convert mm -> m

    # ---------- row-wise helpers ----------

    def _force_magnitude(self, row):
        return math.sqrt(row["Fx"]**2 +  row["Fy"]**2)

    def _force_angle(self, row):
        angle = math.atan2(row["Fy"] , row["Fx"])
        return angle % (2 * math.pi)

    
    def _error_finding(self, row):
        t = row["t"] / 1000.0  # seconds
        path_x = self.center_x + self.radius * math.cos(self.omega0 * t)
        path_y = self.center_y + self.radius * math.sin(self.omega0 * t)
        return math.sqrt( (path_x - row["x"])**2 + (path_y - row["y"])**2  )

    # ---------- dataframe helpers ----------

    def _compute_speed(self, df: pd.DataFrame) -> pd.DataFrame:
        """
        Compute speed (m/s) from x,y positions in meters and t_ms timestamps.
        Adds a new column 'speed' to df.
        """
        x = df["x"].to_numpy()
        y = df["y"].to_numpy()
        t = df["t"].to_numpy() / 1000.0  # seconds

        dx = np.diff(x)
        dy = np.diff(y)
        dt = np.diff(t)

        # Avoid division by zero
        dt[dt == 0] = np.nan

        speed = np.sqrt(dx**2 + dy**2) / dt
        speed_angle = np.atan2(dy, dx)  
        speed_angle = speed_angle % (2*np.pi)

        # First sample has no previous sample
        speed = np.insert(speed, 0, 0.0)
        speed_angle = np.insert(speed_angle, 0, 0.0)

        df["speed"] = speed
        df["speed_angle"] = speed_angle
        
        return df

    # ---------- public main method ----------

    def load_and_clean(self, path: str) -> pd.DataFrame:
        """
        Load a CSV and do:
          - time shift so t_ms starts at 0
          - convert x,y from mm to meters
          - compute |F| and force angle
          - compute trajectory error relative to circle
          - compute speed
          - drop unused columns
        """
        print(f"Loading: {path}")
        df = pd.read_csv(path)

        # time start at 0
        xStart = df["x"].iloc[0]
        df = df[df["x"] > xStart - 0.3].copy()  # .copy() to avoid SettingWithCopy warnings
                        
        df["t"] = df["t_ms"] / 1000        

        
        df["t"] = df["t"] - df["t"].iloc[0]
        
        t = df["t"]
        


        # geometry mm -> m
        df["x"] = df["x"] / 1000.0
        df["y"] = df["y"] / 1000.0

        # Force features
        df["F"] = df.apply(self._force_magnitude, axis=1)
        df["F_angle"] = df.apply(self._force_angle, axis=1)


        path_x = self.center_x + self.radius * np.cos(self.omega0 * t)
        path_y = self.center_y + self.radius * np.sin(self.omega0 * t)

        df["dot"] =  (np.atan2(path_y,path_x) + np.pi/2 ) % (2 * math.pi) - df["F_angle"]
        df["dot"] = np.cos(df["dot"])
        # Error feature
        df["Error"] = df.apply(self._error_finding, axis=1)

        # Speed feature
        df = self._compute_speed(df)

        # ---------- Z-score normalization for F and speed ----------
        # for col in ["F", "speed"]:
        #     mean = df[col].mean()
        #     std = df[col].std(ddof=0)  # population std; ddof=1 also ok
        #     if std == 0 or np.isnan(std):
        #         df[col] = 0.0
        #     else:
        #         df[col] = (df[col] - mean) / std
        # -----------------------------------------------------------

        # Drop columns you don't want to feed to the model
        df = df.drop("t_ms", axis=1)

        df = df.drop(["x", "y"], axis=1)
        df = df.drop(["Fx", "Fy"], axis=1)

        df = df.drop(
            [
                "tau_meas_1", "tau_meas_2", "tau_meas_3", "tau_meas_4",
                "tau_meas_5", "tau_meas_6", "tau_meas_7",
                "tau_ext_1", "tau_ext_2", "tau_ext_3",
                "tau_ext_4", "tau_ext_5", "tau_ext_6", "tau_ext_7",
            ],
            axis=1,
        )

        df = df.drop(["q1", "q2", "q3", "q4", "q5", "q6", "q7"], axis=1)
        df = df.drop(["Fz", "Mx", "My", "Mz", "z"], axis=1)
        

        
        df = df.drop(["F_angle", "speed_angle" , "t"], axis=1)
        
        df = df[df["speed"]>0.0005]
        
        df = df[1:-1]
        
        df = df[["F" , "Error" , "speed" , "dot"]]
        df = df.drop('dot', axis=1)
       


        return df


def main():
    pre = cleanUp()

    good_path = r"csv\PNN(good).csv"
    bad_path  = r"csv\PNN(bad).csv"

    df_good = pre.load_and_clean(good_path)
    df_bad  = pre.load_and_clean(bad_path)

    df_good.to_csv(r"compare\PNN(good)_clean.csv", index=False)
    df_bad.to_csv(r"compare\PNN(bad)_clean.csv", index=False)
    
    df_good.to_csv(r"csv\PNN(good)_clean.csv", index=False)
    df_bad.to_csv(r"csv\PNN(bad)_clean.csv", index=False)

    print(df_good.head())
    print(df_bad.head())
    
    
if __name__ =='__main__':
    main()
