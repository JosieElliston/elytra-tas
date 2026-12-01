//! Export start-room collision geometry and a reference render for the exit-value plot.
use std::path::Path;
use view::{Camera, Scene, Stroke, WorldStyle, color::WHITE};
use world::{BlockPos, Cell, World};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let out = root.join("runs/start-values/visualization");
    std::fs::create_dir_all(&out)?;
    let world = World::load(&root.join("canyon.world.gz"))?;
    let mut boxes = Vec::new();
    for y in 172..177 {
        for z in 163..201 {
            for x in -295..-265 {
                let pos = BlockPos { x, y, z };
                let Cell::Known(id) = world.cell(pos) else {
                    continue;
                };
                let info = world.info(id);
                if info.state.starts_with("minecraft:barrier") {
                    continue;
                }
                for b in world.boxes_at(id, pos) {
                    boxes.push(serde_json::json!({"min":b.min,"max":b.max,"fence":info.state.contains("fence")}));
                }
            }
        }
    }
    std::fs::write(out.join("room.json"), serde_json::to_vec(&boxes)?)?;
    let scene = Scene::new(&world)?;
    let min = [-295., 166., 163.];
    let max = [-260., 178., 201.];
    let camera = Camera::fit(&[min, max]).from(-55., 25.).ortho().margin(25.);
    let mut frame = scene.frame(&camera, 1100, 650);
    frame.style(
        WorldStyle::new()
            .collision()
            .inside(min, max)
            .below_y(176.)
            .desaturate(0.8),
    );
    frame.aabb(
        [-294.1337679438088, 168., 164.],
        [-266., 178., 199.69999998807907],
        Stroke::new(WHITE, 1.5).occluded(0.8),
        None,
    );
    frame.finish().save(out.join("room-reference.png"))?;
    println!("{} collision boxes", boxes.len());
    Ok(())
}
