use avian3d::collider_tree::ColliderTrees;
use avian3d::environment::{PhysicsEnvironment, TransferToEnvironment};
use avian3d::physics_transform::{HierarchyMoves, PhysicsTransformConfig};
use avian3d::prelude::*;
use bevy::{prelude::*, time::TimeUpdateStrategy};
use core::time::Duration;

fn app() -> App {
    app_with(PhysicsPlugins::default())
}

fn app_with(physics: impl PluginGroup) -> App {
    let mut app = App::new();
    app.add_plugins((
        MinimalPlugins,
        TransformPlugin,
        bevy::asset::AssetPlugin::default(),
        bevy::mesh::MeshPlugin,
        physics.build(),
    ))
    .insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_secs_f32(
        1.0 / 60.0,
    )));
    app.finish();
    app
}

fn environment(app: &mut App) -> Entity {
    let env = app.world_mut().spawn(PhysicsEnvironment).id();
    app.world_mut().spawn((
        RigidBody::Static,
        Collider::cuboid(20.0, 1.0, 20.0),
        Transform::from_xyz(0.0, -0.5, 0.0),
        ChildOf(env),
    ));
    env
}

fn proxies_of(app: &App, env: Entity, collider: Entity) -> usize {
    app.world()
        .get::<ColliderTrees>(env)
        .unwrap()
        .iter_trees()
        .flat_map(|tree| tree.proxies.iter())
        .filter(|(_, proxy)| proxy.collider == collider)
        .count()
}

fn step(app: &mut App, frames: usize) {
    for _ in 0..frames {
        app.update();
    }
}

fn round_trip(own_collider: bool) {
    let mut app = app();
    let a = environment(&mut app);
    let b = environment(&mut app);
    let body = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Transform::from_xyz(0.0, 0.5, 0.0),
            ChildOf(a),
        ))
        .id();
    let shape = (Collider::cuboid(1.0, 1.0, 1.0), Transform::default());
    let collider = if own_collider {
        app.world_mut().entity_mut(body).insert(shape.0);
        body
    } else {
        app.world_mut().spawn((shape, ChildOf(body))).id()
    };
    step(&mut app, 30);

    for (from, to) in [(a, b), (b, a), (a, b), (b, a)] {
        app.world_mut().trigger(TransferToEnvironment {
            entity: body,
            world: to,
        });
        step(&mut app, 30);
        assert_eq!(proxies_of(&app, to, collider), 1, "one proxy where it is");
        assert_eq!(proxies_of(&app, from, collider), 0, "none where it was");
        let left = app.world().get::<ContactGraph>(from).unwrap();
        assert_eq!(
            left.contact_pairs_with(collider).count(),
            0,
            "no pairs where it was"
        );
    }
}

// A body crosses to another environment and back, resting on each one's floor. A proxy left in
// the environment it left still names the body, and paired with that floor it links the body's
// island id (another environment's) into those islands: "Island IslandId(n) does not exist".
// The body's own collider is also in its `RigidBodyColliders`, and was added twice.
#[test]
fn round_trip_with_own_collider() {
    round_trip(true);
}

// Its colliders were read through the collider query, so a body without one of its own moved none.
#[test]
fn round_trip_with_child_collider() {
    round_trip(false);
}

// A prop's static collider sits under its root; despawning the root removes the collider after
// its ancestors are gone. Its proxy must still leave the tree, and nothing may rest on it after.
#[test]
fn despawned_prop_leaves_no_collider() {
    let mut app = app();
    let env = app.world_mut().spawn(PhysicsEnvironment).id();
    let prop = app
        .world_mut()
        .spawn((Transform::default(), ChildOf(env)))
        .id();
    let part = app
        .world_mut()
        .spawn((Transform::default(), ChildOf(prop)))
        .id();
    let collider = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            Collider::cuboid(4.0, 1.0, 4.0),
            Transform::from_xyz(0.0, -0.5, 0.0),
            ChildOf(part),
        ))
        .id();
    let crate_ = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::cuboid(0.5, 0.5, 0.5),
            Transform::from_xyz(0.0, 0.3, 0.0),
            ChildOf(env),
        ))
        .id();
    step(&mut app, 60);
    assert_eq!(proxies_of(&app, env, collider), 1);
    let rest = app.world().get::<Position>(crate_).unwrap().y;

    app.world_mut().entity_mut(prop).despawn();
    step(&mut app, 60);
    assert!(app.world().get_entity(collider).is_err());
    assert_eq!(
        proxies_of(&app, env, collider),
        0,
        "the prop's proxy is gone"
    );
    let now = app.world().get::<Position>(crate_).unwrap().y;
    assert!(
        now < rest - 1.0,
        "the crate falls where the prop was: {rest} -> {now}"
    );
}

/// A parent rotation that is not exactly unit (a scene file written to four decimals has norm
/// 1.00005) must not make a static child drift: the Transform -> Position -> Transform round trip
/// inverts the parent's rotation, and `Quat::inverse` is only the conjugate, so each pass gained
/// the quaternion's squared norm and a placed building's pieces climbed every physics step.
#[test]
fn non_unit_parent_rotation_does_not_drift_a_static_child() {
    let mut app = app();
    let env = environment(&mut app);
    let prop = app
        .world_mut()
        .spawn((
            Transform {
                translation: Vec3::new(-25.0, 0.0, 24.0),
                rotation: Quat::from_xyzw(0.0, 0.9239, 0.0, 0.3827),
                scale: Vec3::splat(0.6),
            },
            ChildOf(env),
        ))
        .id();
    assert!(
        (app.world()
            .get::<Transform>(prop)
            .unwrap()
            .rotation
            .length()
            - 1.0)
            .abs()
            > 1e-5
    );
    let local = Vec3::new(0.02, 15.7, -0.23);
    let child = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            Collider::cuboid(1.0, 1.0, 1.0),
            Transform::from_translation(local),
            ChildOf(prop),
        ))
        .id();
    step(&mut app, 240);
    let now = app.world().get::<Transform>(child).unwrap();
    assert!(
        now.translation.distance(local) < 1e-3,
        "the child drifted from {local} to {} in 240 steps",
        now.translation
    );
    assert!(
        (now.rotation.length() - 1.0).abs() < 1e-4,
        "rotation norm {}",
        now.rotation.length()
    );
}

/// Frames, of `frames` after ten to settle in, in which `collider`'s bounds changed.
fn restless_frames(app: &mut App, collider: Entity, frames: usize) -> usize {
    let changed_at = |app: &mut App| {
        app.world_mut()
            .run_system_cached_with(
                |In(e): In<Entity>, aabbs: Query<Ref<ColliderAabb>>| {
                    aabbs.get(e).unwrap().last_changed().get()
                },
                collider,
            )
            .unwrap()
    };
    step(app, 10);
    let mut last = changed_at(app);
    let mut moved = 0;
    for _ in 0..frames {
        app.update();
        let now = changed_at(app);
        if now != last {
            moved += 1;
        }
        last = now;
    }
    moved
}

/// A host's stand-in: lists each entity whose `Transform` changed value since the last step.
fn list_moves(
    transforms: Query<(Entity, Ref<Transform>)>,
    mut last: Local<bevy::platform::collections::HashMap<Entity, Transform>>,
    mut moves: ResMut<HierarchyMoves>,
) {
    for (entity, transform) in &transforms {
        if !transform.is_changed() {
            continue;
        }
        if last.insert(entity, *transform) != Some(*transform) {
            moves.0.push(entity);
        }
    }
}

/// A static collider under a placement whose rotation is not exactly unit (home's, written to four
/// decimals, 0.7071: norm 0.99998; or a baked tilt whose f32 rounding lands a hair under 1, one of
/// Northshire's nineteen kobold buckets) must come to rest, its `Transform` untouched. Transform -> Position -> Transform did not round-trip: the `Rotation` took the
/// non-unit product, `angle_between` (which assumes unit quaternions) read 1.4 degrees between it
/// and the same value, so it was written every step, and `position_to_transform` wrote the
/// collider's `Transform` back off by the squared norm, which the host saw move. Its bounds
/// changed every frame for good (zero's home: the armory case and five bottles; Northshire: a
/// kobold bucket), and a place with such a collider never rests.
// The case's rotation is written to four decimals on purpose, not FRAC_1_SQRT_2.
#[allow(clippy::approx_constant)]
fn static_child_rests(hierarchy_moves: bool) {
    for (what, tile, placed, rotation) in [
        (
            "home's armory case",
            Vec3::ZERO,
            Vec3::new(-11.67, 0.01, -1.6),
            Quat::from_xyzw(0.0, 0.7071, 0.0, 0.7071),
        ),
        (
            "Northshire's kobold bucket",
            Vec3::new(487.68, -75.1436, -487.68),
            Vec3::new(-162.28307, 52.602055, -151.13853),
            Quat::from_xyzw(0.085643716, 0.7952278, 0.11106394, 0.58986646),
        ),
    ] {
        let mut app = app();
        if hierarchy_moves {
            app.insert_resource(PhysicsTransformConfig {
                propagate_before_physics: false,
                hierarchy_moves: true,
                ..default()
            })
            .add_systems(FixedPostUpdate, list_moves.before(PhysicsSystems::First));
        }
        let env = environment(&mut app);
        let tile = app
            .world_mut()
            .spawn((Transform::from_translation(tile), ChildOf(env)))
            .id();
        let prop = app
            .world_mut()
            .spawn((
                Transform::from_translation(placed).with_rotation(rotation),
                ChildOf(tile),
            ))
            .id();
        let collider = app
            .world_mut()
            .spawn((
                RigidBody::Static,
                Collider::cuboid(0.6, 0.7, 0.6),
                Transform::default(),
                ChildOf(prop),
            ))
            .id();
        let moved = restless_frames(&mut app, collider, 120);
        let local = *app.world().get::<Transform>(collider).unwrap();
        assert_eq!(
            moved, 0,
            "{what} (hierarchy_moves {hierarchy_moves}): its bounds changed in {moved} of 120 \
             frames; its Transform is now {local:?}"
        );
        assert_eq!(
            local,
            Transform::default(),
            "{what}: its Transform was rewritten"
        );
    }
}

#[test]
fn static_child_of_a_non_unit_rotation_rests() {
    static_child_rests(false);
}

#[test]
fn static_child_of_a_non_unit_rotation_rests_with_hierarchy_moves() {
    static_child_rests(true);
}

/// What stands in a thrown thing's way in [`flies_past`], and what of the pair is filtered.
struct Post {
    body: RigidBody,
    /// It moves off before the thrown thing at this (m/s).
    speed: f32,
    /// Added to the post, and to the thrown thing.
    of: fn(&mut EntityWorldMut),
    thrown: fn(&mut EntityWorldMut),
    jointed: bool,
}

impl Default for Post {
    fn default() -> Self {
        Self {
            body: RigidBody::Kinematic,
            speed: 0.1,
            of: |_| {},
            thrown: |_| {},
            jointed: false,
        }
    }
}

/// Whether a small body thrown at a post at 10 m/s is past it half a second later.
fn flies_past(mut app: App, post: Post) -> bool {
    let env = environment(&mut app);
    let mut standing = app.world_mut().spawn((
        post.body,
        Collider::capsule(0.3, 1.2),
        Transform::from_xyz(0.0, 1.5, 0.0),
        ChildOf(env),
    ));
    (post.of)(&mut standing);
    let standing = standing.id();
    let mut thrown = app.world_mut().spawn((
        RigidBody::Dynamic,
        Collider::cuboid(0.2, 0.03, 0.3),
        GravityScale(0.0),
        Transform::from_xyz(-0.8, 1.5, 0.0),
        ChildOf(env),
    ));
    (post.thrown)(&mut thrown);
    let thrown = thrown.id();
    if post.jointed {
        // Slack enough never to pull.
        app.world_mut().spawn((
            DistanceJoint::new(standing, thrown).with_limits(0.0, 100.0),
            JointCollisionDisabled,
        ));
    }
    step(&mut app, 5);
    for (body, speed) in [(standing, post.speed), (thrown, 10.0)] {
        app.world_mut()
            .entity_mut(body)
            .insert(LinearVelocity(Vec3::X * speed));
    }
    step(&mut app, 30);
    let x = |body| app.world().get::<Position>(body).unwrap().x;
    x(thrown) > x(standing) + 0.5
}

/// Layers by which a post and what is thrown at it leave each other alone.
fn passes_the_thrown(post: &mut EntityWorldMut) {
    post.insert(CollisionLayers::new(LayerMask(1), LayerMask(!2)));
}

fn is_thrown(thrown: &mut EntityWorldMut) {
    thrown.insert(CollisionLayers::new(LayerMask(2), LayerMask::ALL));
}

/// A fast body goes on past what its collision layers let it pass, standing or moving off before
/// it. Stopped by the sweep at the player's body, whose layers leave out what the player holds, a
/// carried book stuck to a running player's back, its velocity still full, until it was let go of.
#[test]
fn a_fast_body_passes_what_its_layers_pass() {
    for speed in [0.0, 0.1, 1.0, 3.0, 6.0] {
        let post = Post {
            speed,
            of: passes_the_thrown,
            thrown: is_thrown,
            ..default()
        };
        assert!(
            flies_past(app(), post),
            "stopped by what it passes, moving off at {speed} m/s"
        );
    }
}

/// The same body is stopped by what it does collide with: a post that moves off, and a wall
/// thinner than its way in a step.
#[test]
fn a_fast_body_is_stopped_by_what_it_collides_with() {
    for speed in [0.0, 0.1, 1.0, 3.0, 6.0] {
        let post = Post { speed, ..default() };
        assert!(!flies_past(app(), post), "through it at {speed} m/s");
    }
    let wall = Post {
        body: RigidBody::Static,
        speed: 0.0,
        of: |wall| {
            wall.insert(Collider::cuboid(0.02, 2.0, 2.0));
        },
        ..default()
    };
    assert!(!flies_past(app(), wall), "through a thin wall");
}

/// A sensor, on either side of the pair, and a disabled collider stop nothing.
#[test]
fn a_fast_body_passes_sensors_and_disabled_colliders() {
    fn sensor(of: &mut EntityWorldMut) {
        of.insert(Sensor);
    }
    fn disabled(of: &mut EntityWorldMut) {
        of.insert(ColliderDisabled);
    }
    type Side = fn(&mut EntityWorldMut);
    let none: Side = |_| {};
    let sides: [(&str, Side, Side); 4] = [
        ("a sensor", sensor, none),
        ("as a sensor", none, sensor),
        ("a disabled collider", disabled, none),
        ("as a disabled collider", none, disabled),
    ];
    for (what, of, thrown) in sides {
        let post = Post {
            of,
            thrown,
            ..default()
        };
        assert!(flies_past(app(), post), "stopped: {what}");
    }
}

/// Bodies whose joint disables contacts between them pass each other.
#[test]
fn a_fast_body_passes_what_its_joint_leaves_out() {
    let post = Post {
        jointed: true,
        ..default()
    };
    assert!(
        flies_past(app(), post),
        "stopped by the body it is jointed to"
    );
}

/// A pair the game's own hook filters out is no more in the way of a fast body than it is a
/// contact, whichever of the two asks for the hook; one it leaves in still stops it.
#[test]
fn a_fast_body_passes_what_a_hook_filters_out() {
    #[derive(Component)]
    struct Ghost;

    #[derive(bevy::ecs::system::SystemParam)]
    struct NoGhosts<'w, 's>(Query<'w, 's, (), With<Ghost>>);

    impl CollisionHooks for NoGhosts<'_, '_> {
        fn filter_pairs(&self, a: Entity, b: Entity, _: &mut Commands) -> bool {
            !self.0.contains(a) && !self.0.contains(b)
        }
    }

    fn hooked(of: &mut EntityWorldMut) {
        of.insert(ActiveCollisionHooks::FILTER_PAIRS);
    }
    fn ghost(of: &mut EntityWorldMut) {
        of.insert(Ghost);
    }
    fn hooked_ghost(of: &mut EntityWorldMut) {
        hooked(of);
        ghost(of);
    }
    let app = || app_with(PhysicsPlugins::default().with_collision_hooks::<NoGhosts>());
    let post = Post {
        of: hooked_ghost,
        ..default()
    };
    assert!(flies_past(app(), post), "stopped by a ghost");
    let post = Post {
        of: ghost,
        thrown: hooked,
        ..default()
    };
    assert!(flies_past(app(), post), "stopped by a ghost it asks about");
    let post = Post {
        of: hooked,
        ..default()
    };
    assert!(!flies_past(app(), post), "through what the hook leaves in");
}
