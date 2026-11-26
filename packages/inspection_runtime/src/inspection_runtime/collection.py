"""Server-owned sensor groups; clients may narrow, never expand, recording scope."""
import re


SENSORS = (
    ('mindvision', '工业相机', ('/camera/front/',)),
    ('fisheye', '鱼眼相机', ('/camera/fisheye/',)),
    ('d405', 'D405 深度相机', ('/d405/', '/vision/d405_seam/')),
    ('mid360', '激光雷达 / IMU', ('/livox/',)),
    ('eddy', '涡流传感器', ('/eddy/', '/inspection/eddy_current/')),
    ('emat', '电磁超声', ('/inspection/ultrasound/', '/inspection/emat/')),
    ('chassis', '底盘状态 / 里程计', ('/robot/', '/duct_robot/', '/aft_mapped_to_init')),
    ('other', '其他配置数据', ()),
)
SHARED_TOPICS = {'/tf', '/tf_static', '/diagnostics', '/derived/inspection/fusion_index'}


def sensor_for_topic(topic):
    if topic in SHARED_TOPICS:
        return None
    return next((name for name, _, prefixes in SENSORS if topic.startswith(prefixes)), 'other')


def sensor_catalog(topics):
    # Invalid server configuration must still be reportable by snapshot/error
    # responses; select_topics remains the strict launch-time validator.
    topics = [t for t in topics if isinstance(t, str)] if isinstance(topics, list) else []
    return [{'id': name, 'label': label, 'default_enabled': True,
             'topics': [t for t in topics if sensor_for_topic(t) == name]}
            for name, label, _ in SENSORS if any(sensor_for_topic(t) == name for t in topics)]


def select_topics(topics, required, parameters):
    if (not isinstance(topics, list) or not topics
            or any(not isinstance(t, str) or not re.fullmatch(r'/[A-Za-z_][A-Za-z0-9_/]*', t) for t in topics)
            or len(set(topics)) != len(topics) or not set(required).issubset(topics)):
        raise ValueError('录制话题配置无效，必须明确列出全部必需话题且不能重复或使用通配符')
    catalog = sensor_catalog(topics)
    available = [s['id'] for s in catalog]
    selected = parameters.get('sensors', available)
    if (not isinstance(selected, list) or not selected or any(not isinstance(s, str) for s in selected)
            or len(selected) != len(set(selected)) or not set(selected).issubset(available)):
        raise ValueError('请至少选择一个有效传感器，不能重复或使用未知传感器')
    # Canonical order makes task metadata deterministic across clients.
    selected = [s for s in available if s in selected]
    recorded = [t for t in topics if sensor_for_topic(t) is None or sensor_for_topic(t) in selected]
    return selected, recorded, [t for t in required if t in recorded]
