"""A small JSON Schema validator for the contract schemas in nav/schemas (jsonschema is not in the venv).

It implements the keywords those schemas use and raises SchemaError on any other, so a schema can never pass because a
keyword was silently ignored.
"""
import json
import math
import re
from pathlib import Path

SCHEMAS = Path(__file__).resolve().parents[1] / 'schemas'

ANNOTATIONS = {'$schema', '$id', '$comment', 'title', 'description', 'examples', 'default', '$defs'}
KEYWORDS = {'$ref', 'type', 'enum', 'const', 'properties', 'required', 'additionalProperties', 'items', 'minItems', 'maxItems',
            'minimum', 'maximum', 'exclusiveMinimum', 'minLength', 'maxLength', 'pattern', 'oneOf', 'anyOf', 'allOf', 'not'}
TYPES = {
  'object': lambda x: isinstance(x, dict),
  'array': lambda x: isinstance(x, list),
  'string': lambda x: isinstance(x, str),
  'boolean': lambda x: isinstance(x, bool),
  'null': lambda x: x is None,
  'integer': lambda x: isinstance(x, int) and not isinstance(x, bool),
  'number': lambda x: isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x),
}


class SchemaError(Exception):
  """The schema itself uses something this validator does not implement."""


def load(name: str) -> dict:
  return json.loads((SCHEMAS / name).read_text())


def errors(instance: object, schema: dict, root: dict | None = None, path: str = '$') -> list[str]:
  """Every way the instance breaks the schema, as 'path: reason' strings. Empty when it conforms."""
  root = schema if root is None else root
  unknown = set(schema) - KEYWORDS - ANNOTATIONS
  if unknown:
    raise SchemaError(f'{path}: unsupported keywords {sorted(unknown)}')
  found = []
  for keyword in KEYWORDS & set(schema):
    found += CHECKS[keyword](instance, schema, root, path)
  return found


def validate(instance: object, schema: dict) -> None:
  problems = errors(instance, schema)
  if problems:
    raise AssertionError('\n'.join(problems))


def _ref(instance, schema, root, path):
  ref = schema['$ref']
  if not ref.startswith('#/'):
    raise SchemaError(f'{path}: only local $ref is supported, got {ref}')
  target = root
  for part in ref[2:].split('/'):
    target = target[part]
  return errors(instance, target, root, path)


def _type(instance, schema, root, path):
  types = schema['type'] if isinstance(schema['type'], list) else [schema['type']]
  for t in types:
    if t not in TYPES:
      raise SchemaError(f'{path}: unknown type {t}')
  return [] if any(TYPES[t](instance) for t in types) else [f'{path}: {instance!r:.60} is not {"/".join(types)}']


def _enum(instance, schema, root, path):
  return [] if any(_same(instance, x) for x in schema['enum']) else [f'{path}: {instance!r:.60} is not one of {schema["enum"]}']


def _const(instance, schema, root, path):
  return [] if _same(instance, schema['const']) else [f'{path}: {instance!r:.60} is not {schema["const"]!r}']


def _same(a, b) -> bool:
  return (type(a) is type(b) and a == b) or (TYPES['number'](a) and TYPES['number'](b) and a == b)


def _properties(instance, schema, root, path):
  if not isinstance(instance, dict):
    return []
  return [e for key, sub in schema['properties'].items() if key in instance for e in errors(instance[key], sub, root, f'{path}.{key}')]


def _required(instance, schema, root, path):
  if not isinstance(instance, dict):
    return []
  return [f'{path}: missing {key}' for key in schema['required'] if key not in instance]


def _additional(instance, schema, root, path):
  extra = schema['additionalProperties']
  if not isinstance(instance, dict) or extra is True:
    return []
  if extra is False:
    raise SchemaError(f'{path}: additionalProperties false breaks "both sides ignore unknown fields"')
  known = schema.get('properties', {})
  return [e for key, value in instance.items() if key not in known for e in errors(value, extra, root, f'{path}.{key}')]


def _items(instance, schema, root, path):
  if not isinstance(instance, list):
    return []
  return [e for i, item in enumerate(instance) for e in errors(item, schema['items'], root, f'{path}[{i}]')]


def _bound(name, test, describe):
  def check(instance, schema, root, path):
    if not test(instance, schema[name]):
      return [f'{path}: {instance!r:.60} {describe} {schema[name]}']
    return []
  return check


def _numeric(fn):
  return lambda x, limit: not TYPES['number'](x) or fn(x, limit)


def _sized(kind, fn):
  return lambda x, limit: not TYPES[kind](x) or fn(len(x), limit)


def _pattern(instance, schema, root, path):
  if isinstance(instance, str) and not re.search(schema['pattern'], instance):
    return [f'{path}: {instance!r:.60} does not match {schema["pattern"]}']
  return []


def _one_of(instance, schema, root, path):
  matches = sum(not errors(instance, sub, root, path) for sub in schema['oneOf'])
  return [] if matches == 1 else [f'{path}: matches {matches} of the oneOf shapes, needs exactly 1']


def _any_of(instance, schema, root, path):
  return [] if any(not errors(instance, sub, root, path) for sub in schema['anyOf']) else [f'{path}: matches none of anyOf']


def _all_of(instance, schema, root, path):
  return [e for sub in schema['allOf'] for e in errors(instance, sub, root, path)]


def _not(instance, schema, root, path):
  return [f'{path}: matches a forbidden shape'] if not errors(instance, schema['not'], root, path) else []


CHECKS = {
  '$ref': _ref,
  'type': _type,
  'enum': _enum,
  'const': _const,
  'properties': _properties,
  'required': _required,
  'additionalProperties': _additional,
  'items': _items,
  'minItems': _bound('minItems', _sized('array', lambda n, m: n >= m), 'has fewer items than'),
  'maxItems': _bound('maxItems', _sized('array', lambda n, m: n <= m), 'has more items than'),
  'minimum': _bound('minimum', _numeric(lambda x, m: x >= m), 'is below'),
  'maximum': _bound('maximum', _numeric(lambda x, m: x <= m), 'is above'),
  'exclusiveMinimum': _bound('exclusiveMinimum', _numeric(lambda x, m: x > m), 'is not above'),
  'minLength': _bound('minLength', _sized('string', lambda n, m: n >= m), 'is shorter than'),
  'maxLength': _bound('maxLength', _sized('string', lambda n, m: n <= m), 'is longer than'),
  'pattern': _pattern,
  'oneOf': _one_of,
  'anyOf': _any_of,
  'allOf': _all_of,
  'not': _not,
}
