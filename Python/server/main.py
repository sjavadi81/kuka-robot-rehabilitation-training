from CircleAnimation import CircleAnimation
import math

def main() -> None :
    
    app = CircleAnimation(
        udp_port=30001,
        window_size=(1280, 720),  
        fps=120,
        anim_radius=300,          # in pixels, not tied to window size
        anim_speed=2 * math.pi,   # 1 rotation per second
        udp_scale=1.0,
    )
    app.run()
    
if __name__ == "__main__":
 main()    