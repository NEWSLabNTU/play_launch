import threading

import composition_interfaces.srv
import launch.logging
from launch.action import Action
from launch.launch_context import LaunchContext
from launch.some_substitutions_type import SomeSubstitutionsType_types_tuple
from launch.utilities import (
    is_a_subclass,
    normalize_to_list_of_substitutions,
    perform_substitutions,
)
from launch_ros.actions.composable_node_container import ComposableNodeContainer
from launch_ros.actions.load_composable_nodes import (
    LoadComposableNodes,
    get_composable_node_load_request,
)
from launch_ros.ros_adapters import get_ros_node
from launch_ros.utilities import add_node_name, get_node_name_count

from ..launch_dump import LaunchDump, LoadNodeRecord
from ..utils import log_level_code_to_text, param_to_kv, text_to_kv


def visit_load_composable_nodes(
    load: LoadComposableNodes, context: LaunchContext, dump: LaunchDump
) -> list[Action] | None:
    # resolve target container node name
    target_container = load._LoadComposableNodes__target_container

    if is_a_subclass(target_container, ComposableNodeContainer):
        # Build full node name: namespace + node_name
        # This must match the full ROS node name that will be used at runtime
        # Note: expanded_node_namespace is a property, not a method
        namespace = target_container.expanded_node_namespace
        node_name = target_container.node_name

        # Handle case where node_name already has leading slash (fully qualified)
        if node_name and node_name.startswith("/"):
            load._LoadComposableNodes__final_target_container_name = node_name
        elif namespace == "/":
            load._LoadComposableNodes__final_target_container_name = f"/{node_name}"
        elif namespace.endswith("/"):
            load._LoadComposableNodes__final_target_container_name = f"{namespace}{node_name}"
        else:
            load._LoadComposableNodes__final_target_container_name = f"{namespace}/{node_name}"
    elif isinstance(target_container, SomeSubstitutionsType_types_tuple):
        subs = normalize_to_list_of_substitutions(target_container)
        load._LoadComposableNodes__final_target_container_name = perform_substitutions(
            context, subs
        )
    else:
        load._LoadComposableNodes__logger.error(
            "target container is neither a ComposableNodeContainer nor a SubstitutionType"
        )
        return

    # Create a client to load nodes in the target container.
    load._LoadComposableNodes__rclpy_load_node_client = get_ros_node(context).create_client(
        composition_interfaces.srv.LoadNode,
        f"{load._LoadComposableNodes__final_target_container_name}/_container/load_node",
    )

    # Generate load requests before execute() exits to avoid race with context changing
    # due to scope change (e.g. if loading nodes from within a GroupAction).

    load_node_requests = []
    for node_description in load._LoadComposableNodes__composable_node_descriptions:
        request = get_composable_node_load_request(node_description, context)
        load_node_requests.append(request)
        params = [param_to_kv(param) for param in request.parameters]

        record = LoadNodeRecord(
            package=request.package_name,
            plugin=request.plugin_name,
            target_container_name=load._LoadComposableNodes__final_target_container_name,
            node_name=request.node_name,
            namespace=request.node_namespace,
            log_level=log_level_code_to_text(request.log_level),
            remaps=[text_to_kv(expr) for expr in request.remap_rules],
            params=params,
            extra_args=dict(param_to_kv(param) for param in request.extra_arguments),
            scope=dump.current_scope_id,
            global_param_names=global_only_names(context, params),
        )
        dump.load_node.append(record)

    # context.add_completion_future(
    #     context.asyncio_loop.run_in_executor(
    #         None, load_in_sequence, load, load_node_requests, context
    #     )
    # )


def global_only_names(context: LaunchContext, params: list[tuple[str, str]]) -> list[str]:
    """The global parameters (SetParameter) the node does not set itself (#373).

    `get_composable_node_load_request` puts every global ahead of the node's
    own parameters and keeps both. A scope can hold one global twice (Autoware
    includes vehicle_info.launch.py's SetParameter more than once), so a name
    is the node's own only where the request has it more often than the
    globals do.
    """
    names = [name for name, _ in params]
    globals_ = [
        p[0] for p in context.launch_configurations.get("global_params", []) if isinstance(p, tuple)
    ]
    out = []
    for name in globals_:
        if names.count(name) <= globals_.count(name) and name not in out:
            out.append(name)
    return out


def load_node(
    load: LoadComposableNodes,
    request: composition_interfaces.srv.LoadNode.Request,
    context: LaunchContext,
) -> None:
    """
    Load node synchronously.

    :param request: service request to load a node
    :param context: current launch context
    """
    while not load._LoadComposableNodes__rclpy_load_node_client.wait_for_service(timeout_sec=1.0):
        if context.is_shutdown:
            load._LoadComposableNodes__logger.warning(
                f"Abandoning wait for the '{load._LoadComposableNodes__rclpy_load_node_client.srv_name}' service, due to shutdown."
            )
            return

    # Asynchronously wait on service call so that we can periodically check for shutdown
    event = threading.Event()

    def unblock(future):
        nonlocal event
        event.set()

    load._LoadComposableNodes__logger.debug(
        f"Calling the '{load._LoadComposableNodes__rclpy_load_node_client.srv_name}' service with request '{request}'"
    )

    response_future = load._LoadComposableNodes__rclpy_load_node_client.call_async(request)
    response_future.add_done_callback(unblock)

    while not event.wait(1.0):
        if context.is_shutdown:
            load._LoadComposableNodes__logger.warning(
                f"Abandoning wait for the '{load._LoadComposableNodes__rclpy_load_node_client.srv_name}' service response, due to shutdown.",
            )
            response_future.cancel()
            return

    # Get response
    if response_future.exception() is not None:
        raise response_future.exception()
    response = response_future.result()

    load._LoadComposableNodes__logger.debug(f"Received response '{response}'")

    node_name = response.full_node_name if response.full_node_name else request.node_name
    if response.success:
        if node_name is not None:
            add_node_name(context, node_name)
            node_name_count = get_node_name_count(context, node_name)
            if node_name_count > 1:
                container_logger = launch.logging.get_logger(
                    load._LoadComposableNodes__final_target_container_name
                )
                container_logger.warning(
                    f"there are now at least {node_name_count} nodes with the name {node_name} created within this "
                    "launch context"
                )
        load._LoadComposableNodes__logger.info(
            f"Loaded node '{response.full_node_name}' in container '{load._LoadComposableNodes__final_target_container_name}'"
        )
    else:
        load._LoadComposableNodes__logger.error(
            f"Failed to load node '{node_name}' of type '{request.plugin_name}' in container '{load._LoadComposableNodes__final_target_container_name}': {response.error_message}"
        )


def load_in_sequence(
    load: LoadComposableNodes,
    load_node_requests: list[composition_interfaces.srv.LoadNode.Request],
    context: LaunchContext,
) -> None:
    """
    Load composable nodes sequentially.

    :param load_node_requests: a list of LoadNode service requests to execute
    :param context: current launch context
    """
    next_load_node_request = load_node_requests[0]
    load_node_requests = load_node_requests[1:]
    load_node(load, next_load_node_request, context)
    if len(load_node_requests) > 0:
        context.add_completion_future(
            context.asyncio_loop.run_in_executor(
                None, load_in_sequence, load, load_node_requests, context
            )
        )
