# rost2 shim of ament_index_python (packages, resources, search_paths).
import os
import pathlib
import warnings

RESOURCE_INDEX_SUBFOLDER = 'share/ament_index/resource_index'
AMENT_PREFIX_PATH_ENV_VAR = 'AMENT_PREFIX_PATH'


class PackageNotFoundError(KeyError):
    pass


class InvalidResourceTypeNameError(ValueError):
    pass


class InvalidResourceNameError(ValueError):
    pass


def get_search_paths():
    ament_prefix_path = os.environ.get(AMENT_PREFIX_PATH_ENV_VAR)
    if not ament_prefix_path:
        raise EnvironmentError(
            "Environment variable '{}' is not set or empty".format(AMENT_PREFIX_PATH_ENV_VAR))
    paths = ament_prefix_path.split(os.pathsep)
    return [p for p in paths if p and os.path.exists(p)]


def _name_check(resource_type, resource_name=None):
    if not resource_type:
        raise InvalidResourceTypeNameError('Resource type must not be empty')
    if '/' in resource_type or '\\' in resource_type:
        raise InvalidResourceTypeNameError("Resource type '{}' is invalid".format(resource_type))


def get_resource(resource_type, resource_name):
    _name_check(resource_type)
    for path in get_search_paths():
        resource_path = os.path.join(path, RESOURCE_INDEX_SUBFOLDER, resource_type, resource_name)
        if os.path.isfile(resource_path):
            with open(resource_path, 'r') as h:
                return h.read(), path
    raise LookupError(
        "Could not find the resource '{}' of type '{}'".format(resource_name, resource_type))


def get_resources(resource_type):
    _name_check(resource_type)
    resources = {}
    for path in get_search_paths():
        resource_path = os.path.join(path, RESOURCE_INDEX_SUBFOLDER, resource_type)
        if os.path.isdir(resource_path):
            for resource in os.listdir(resource_path):
                if resource.startswith('.'):
                    continue
                if resource not in resources:
                    resources[resource] = path
    return resources


def has_resource(resource_type, resource_name):
    _name_check(resource_type)
    for path in get_search_paths():
        if os.path.isfile(os.path.join(path, RESOURCE_INDEX_SUBFOLDER, resource_type, resource_name)):
            return path
    return None


def get_packages_with_prefixes():
    return get_resources('packages')


def get_package_prefix(package_name):
    if '/' in package_name or '\\' in package_name:
        raise ValueError("'{}' is not a valid package name".format(package_name))
    try:
        content, package_prefix = get_resource('packages', package_name)
    except LookupError:
        raise PackageNotFoundError(
            "package '{}' not found, searching: {}".format(package_name, get_search_paths()))
    return package_prefix


def get_package_share_directory(package_name, print_warning=True):
    path = os.path.join(get_package_prefix(package_name), 'share', package_name)
    if print_warning and not os.path.exists(path):
        warnings.warn(f'Share directory for {package_name} ({path}) does not exist.', stacklevel=2)
    return path


def get_package_share_path(package_name, print_warning=True):
    return pathlib.Path(get_package_share_directory(package_name, print_warning))


__all__ = [
    'get_package_prefix', 'get_package_share_directory', 'get_package_share_path',
    'get_packages_with_prefixes', 'PackageNotFoundError', 'get_resource', 'get_resources',
    'has_resource', 'get_search_paths', 'InvalidResourceTypeNameError', 'InvalidResourceNameError',
]
