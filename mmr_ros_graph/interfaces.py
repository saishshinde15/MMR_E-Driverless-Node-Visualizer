"""ROS 2 message, service, and action schema inspection (`ros2 interface show` in-process)."""

from pathlib import Path
import re

from mmr_ros_graph.model import json_safe


VALID_KINDS = ('msg', 'srv', 'action')
_IDENT_RE = re.compile(r'^[A-Za-z0-9_]+$')


def parse_interface_name(interface_type):
    """Parse `'pkg/kind/Name'` (or `'pkg/Name'` msg shorthand) into `(pkg, kind, name, normalized)`."""
    cleaned = (interface_type or '').strip().lstrip('/')
    parts = cleaned.split('/')
    if len(parts) == 2:
        pkg, name = parts
        kind = 'msg'
    elif len(parts) == 3:
        pkg, kind, name = parts
    else:
        raise ValueError(f'Invalid interface type format: {interface_type!r}')

    if kind not in VALID_KINDS or not _IDENT_RE.match(pkg) or not _IDENT_RE.match(name):
        raise ValueError(f'Invalid ROS interface identifier: {interface_type!r}')
    return pkg, kind, name, f'{pkg}/{kind}/{name}'


def read_interface_definition(pkg, kind, name):
    """Read raw `.msg`/`.srv`/`.action` definition text + comments from ROS share files if installed."""
    try:
        from ament_index_python.packages import get_package_share_directory

        path = Path(get_package_share_directory(pkg)) / kind / f'{name}.{kind}'
        if path.is_file():
            return path.read_text(encoding='utf-8', errors='replace').strip()
    except Exception:  # noqa: BLE001
        return ''
    return ''


def _extract_fields(cls):
    """Return `[{'name': ..., 'type': ...}]` from a ROS message/part class."""
    raw = cls.get_fields_and_field_types() if hasattr(cls, 'get_fields_and_field_types') else {}
    return [{'name': str(fname), 'type': str(ftype)} for fname, ftype in raw.items()]


def describe_interface(interface_type, loader=None, def_reader=None, to_ordereddict=None):
    """Return fields, raw `.msg/.srv/.action` definition, and sample service request for `interface_type`."""
    try:
        pkg, kind, name, normalized = parse_interface_name(interface_type)
    except ValueError as exc:
        return {
            'type': interface_type or '',
            'kind': '',
            'definition': '',
            'sections': [],
            'example_request': None,
            'error': str(exc),
        }

    if loader is None:
        try:
            from rosidl_runtime_py.utilities import get_interface
            loader = get_interface
        except ImportError as exc:
            return {
                'type': normalized,
                'kind': kind,
                'definition': '',
                'sections': [],
                'example_request': None,
                'error': f'rosidl_runtime_py unavailable: {exc}',
            }

    if def_reader is None:
        def_reader = read_interface_definition

    if to_ordereddict is None:
        try:
            from rosidl_runtime_py.convert import message_to_ordereddict
            to_ordereddict = message_to_ordereddict
        except ImportError:
            to_ordereddict = None

    try:
        iface = loader(normalized)
    except Exception as exc:  # noqa: BLE001
        return {
            'type': normalized,
            'kind': kind,
            'definition': def_reader(pkg, kind, name),
            'sections': [],
            'example_request': None,
            'error': f'Cannot load interface {normalized}: {exc}',
        }

    sections = []
    example_request = None
    if kind == 'msg':
        sections.append({'title': 'Fields', 'fields': _extract_fields(iface)})
    elif kind == 'srv':
        req_cls = getattr(iface, 'Request', None)
        resp_cls = getattr(iface, 'Response', None)
        if req_cls is not None:
            sections.append({'title': 'Request', 'fields': _extract_fields(req_cls)})
            if to_ordereddict is not None:
                try:
                    example_request = json_safe(to_ordereddict(req_cls()))
                except Exception:  # noqa: BLE001
                    example_request = {}
        if resp_cls is not None:
            sections.append({'title': 'Response', 'fields': _extract_fields(resp_cls)})
    elif kind == 'action':
        for part_name in ('Goal', 'Result', 'Feedback'):
            part_cls = getattr(iface, part_name, None)
            if part_cls is not None:
                sections.append({'title': part_name, 'fields': _extract_fields(part_cls)})

    return {
        'type': normalized,
        'kind': kind,
        'definition': def_reader(pkg, kind, name),
        'sections': sections,
        'example_request': example_request,
        'error': '',
    }
