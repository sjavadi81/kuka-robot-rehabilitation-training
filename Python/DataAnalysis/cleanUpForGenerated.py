import math
import numpy as np
import pandas as pd
import glob


class cleanUpForGenerated:
    def __init__(self,
                 radius_m: float = 0.1,
                 omega0: float = 0.8,
                 center_x_m: float = 0.0,
                 center_y_mm: float = 632.494):

        self.radius = radius_m
        self.omega0 = omega0
        self.center_x = center_x_m
        self.center_y = center_y_mm / 1000.0  # convert mm → m

    # ---------- row-wise helpers ----------

    def _force_magnitude(self, row):
        return math.sqrt(row["Fx"]**2 + row["Fy"]**2)

    def _force_angle(self, row):
        angle = math.atan2(row["Fy"], row["Fx"])
        return  angle % (2 * math.pi)
    
    
    def _error_finding(self, row):
        return math.sqrt(row["errX"]**2 + row["errY"]**2)

    # ---------- dataframe helpers ----------

    def _compute_speed(self, df: pd.DataFrame) -> pd.DataFrame:
        x = df["X"].to_numpy()
        y = df["Y"].to_numpy()
        t = df["t"].to_numpy()

        dx = np.diff(x)
        dy = np.diff(y)
        dt = np.diff(t)

        dt[dt == 0] = np.nan

        speed = np.sqrt(dx**2 + dy**2) / dt
        angle = np.atan2(dy, dx)
        angle = angle % (2*np.pi)


        speed = np.insert(speed, 0, 0.0)
        angle = np.insert(angle, 0, 0.0)

        df["speed"] = speed
        return df

    # ---------- core clean logic shared by both entry points ----------

    def _clean_core(self, df: pd.DataFrame) -> pd.DataFrame:
        # Force features
        df["F"] = df.apply(self._force_magnitude, axis=1)
        df["F_angle"] = df.apply(self._force_angle, axis=1)

        # Error feature
        df["Error"] = df.apply(self._error_finding, axis=1)

        # Speed feature
        df = self._compute_speed(df)

        # Drop raw force components
        df = df.drop(["Fx", "Fy"], axis=1)

        xDes = df["X"] + df["errX"]
        yDes = df["Y"] + df["errY"]
        df["dot"] = (np.atan2(yDes,xDes) + np.pi/2 ) % (2 * math.pi) - df["F_angle"]
        df["dot"] = np.cos(df["dot"])


        df = df.drop(["F_angle"], axis=1)
        df = df.drop(["X", "Y", "errX", "errY"], axis=1)
        
        # ---------- Z-score normalization for F and speed ----------
        # for col in ["F", "speed"]:
        #     mean = df[col].mean()
        #     std = df[col].std(ddof=0)
        #     if std == 0 or np.isnan(std):
        #         df[col] = 0.0
        #     else:
        #         df[col] = (df[col] - mean) / std
        # -----------------------------------------------------------


        # remove t <= 0
        df = df[df["t"] > 0]
        df = df.drop('t', axis=1)

        df = df.iloc[5:-5]

        df = df[["F" , "Error" , "speed" , "dot"]]
        df = df.drop('dot', axis=1)


        return df

    # ---------- public methods ----------

    # Option 1: from CSV path (existing)
    def load_and_clean(self, path: str) -> pd.DataFrame:
        df = pd.read_csv(path)
        return self._clean_core(df)

    # ✔ NEW: Option 2: clean an existing DataFrame
    def clean_df(self, df: pd.DataFrame) -> pd.DataFrame:
        return self._clean_core(df)


# -------------------------
# Example usage
# -------------------------


def main():
    pre = cleanUpForGenerated()

    # Get all CSV files in the folder
    csv_files = glob.glob("csv_gen/*.csv")

    dfs = []
    for file in csv_files:
        raw_df = pd.read_csv(file)
        clean_df = pre.clean_df(raw_df)
        dfs.append(clean_df)

    # Concatenate all cleaned DataFrames
    df = pd.concat(dfs, ignore_index=True)
    print(df.tail())

    df.to_csv(r"compare/generated_clean.csv", index=False)



if __name__ == "__main__":
    main()
