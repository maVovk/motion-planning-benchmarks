"""Отдельно измеряем этапы построения MVT в исходной реализации со списками Python."""
from bench import now, pc, np, scenes, r_max, random, csv, digest
from compare import refs

order = scenes.copy()
random.Random(42).shuffle(order)
with open('stages.csv','w',buffering=1) as out:
    w = csv.writer(out)
    w.writerow('scene index sampling_ns tolist_ns binding_ns filter_ns build_call_ns build_ns'.split())
    for name,p in order:
        start = now()
        samples = pc.problem_to_pointcloud(p,10000)
        sampled = now()
        raw = samples.tolist()
        del samples
        listed = now()
        origin = pc.ROBOT_FIRST_JOINT_LOCATIONS['panda']
        radius = pc.ROBOT_MAX_RADII['panda']
        lo,hi = np.asarray(origin)-radius, np.asarray(origin)+radius
        points,ft = pc.filter_pointcloud_centervox(raw,.031,radius,origin,lo,hi)
        filtered = now()
        env = pc.Environment()
        bt = env.add_pointcloud_mvt(points,r_max,lo,hi,pc.POINT_RADIUS)
        built = now()
        assert digest(points)==refs[name,str(p['index'])]['hash']
        w.writerow([name,p['index'],sampled-start,listed-sampled,filtered-listed,ft,built-filtered,bt])
        del env,points,raw
