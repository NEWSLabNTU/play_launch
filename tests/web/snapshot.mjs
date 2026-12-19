// A hand-made `/api/graph` v2 snapshot for the web UI's unit tests, shaped
// like `graph_endpoints.launch.xml` plus the cases the page must filter:
// a hidden topic, infrastructure, play_launch's own node, a tf2 helper
// node, a debug output nobody takes, a second namespace, and a topic only
// the container's composables use.

const qos = { reliability: 'reliable', durability: 'volatile', history: 'keep_last(10)', deadline_ms: 'inf', lifespan_ms: 'inf', liveliness: 'automatic' };

function traffic(rate, flags = []) {
    return { rate_hz: rate, messages: Math.round(rate * 10), since_last_s: rate > 0 ? 0.5 : null, latency_p95_ms: null, flags };
}

function ep(node, t) {
    return { node, qos, traffic: t === undefined ? null : t };
}

function node(fqn, role, member, eps = {}, extra = {}) {
    return {
        fqn, member_id: member, matched_by: member ? 'name' : 'none', role,
        container: null, duplicate: false,
        endpoints: {
            publishers: [], subscribers: [], servers: [], clients: [],
            action_servers: [], action_clients: [], ...eps,
        },
        ...extra,
    };
}

export function snapshot({ measured = true } = {}) {
    const t = (rate, flags) => (measured ? traffic(rate, flags) : undefined);
    return {
        version: 2,
        traffic: measured,
        nodes: [
            node('/ge/ge_container', 'container', 'node:/ge/ge_container', {
                publishers: ['/rosout'], servers: ['/ge/ge_container/_container/load_node'],
            }),
            node('/ge/ctalker', 'composable', 'composable:/ge/ctalker', {
                publishers: ['/ge/chatter', '/ge/internal', '/rosout'],
            }, { container: '/ge/ge_container' }),
            node('/ge/clistener', 'composable', 'composable:/ge/clistener', {
                subscribers: ['/ge/chatter', '/ge/internal'], publishers: ['/rosout'],
            }, { container: '/ge/ge_container' }),
            node('/ge/talker', 'process', 'node:/ge/talker-1', {
                publishers: ['/ge/chatter', '/ge/debug', '/rosout'],
                servers: ['/ge/talker/describe_parameters'],
            }, { matched_by: 'namespace' }),
            node('/ge/named_listener', 'process', 'node:/ge/named_listener', {
                subscribers: ['/ge/remapped_chatter', '/ge/_hidden'],
            }),
            node('/ge/fib_server', 'process', 'node:/ge/fib_server', {
                action_servers: ['/ge/fibonacci'],
            }),
            node('/ge/adder', 'process', 'node:/ge/adder', { servers: ['/ge/add_two_ints'] }),
            node('/other/cmd', 'process', 'node:/other/cmd', {
                subscribers: ['/ge/chatter'], clients: ['/ge/add_two_ints'],
            }),
            node('/ge/transform_listener_impl_5f2a', 'helper', null, { subscribers: ['/tf'] }),
            node('/play_launch_1234', 'own', null, { subscribers: ['/rosout'] }),
        ],
        topics: [
            {
                name: '/ge/chatter', types: ['std_msgs/msg/String'], hidden: false, infra: false,
                publishers: [ep('/ge/ctalker', t(1)), ep('/ge/talker', t(1))],
                subscribers: [ep('/ge/clistener', t(2)), ep('/other/cmd', t(2, [{ kind: 'advisory', code: 'take_deficit', message: 'polls' }]))],
                traffic: measured ? { status: 'flowing', publish_rate_hz: 2, measured: 4 } : null,
            },
            {
                name: '/ge/internal', types: ['std_msgs/msg/String'], hidden: false, infra: false,
                publishers: [ep('/ge/ctalker', t(5))], subscribers: [ep('/ge/clistener', t(5))],
                traffic: measured ? { status: 'flowing', publish_rate_hz: 5, measured: 2 } : null,
            },
            {
                name: '/ge/debug', types: ['std_msgs/msg/String'], hidden: false, infra: false,
                publishers: [ep('/ge/talker', t(1))], subscribers: [],
                traffic: measured ? { status: 'flowing', publish_rate_hz: 1, measured: 1 } : null,
            },
            {
                name: '/ge/remapped_chatter', types: ['std_msgs/msg/String'], hidden: false, infra: false,
                publishers: [], subscribers: [ep('/ge/named_listener', t(0))],
                traffic: measured ? { status: 'silent', publish_rate_hz: 0, measured: 1 } : null,
            },
            {
                name: '/ge/_hidden', types: ['std_msgs/msg/String'], hidden: true, infra: false,
                publishers: [], subscribers: [ep('/ge/named_listener')], traffic: null,
            },
            {
                name: '/rosout', types: ['rcl_interfaces/msg/Log'], hidden: false, infra: true,
                publishers: [ep('/ge/ge_container'), ep('/ge/ctalker'), ep('/ge/clistener'), ep('/ge/talker')],
                subscribers: [ep('/play_launch_1234')], traffic: null,
            },
            {
                name: '/tf', types: ['tf2_msgs/msg/TFMessage'], hidden: false, infra: true,
                publishers: [], subscribers: [ep('/ge/transform_listener_impl_5f2a')], traffic: null,
            },
        ],
        services: [
            { name: '/ge/add_two_ints', types: ['example_interfaces/srv/AddTwoInts'], hidden: false, infra: false, servers: ['/ge/adder'], clients: ['/other/cmd'] },
            { name: '/ge/talker/describe_parameters', types: ['rcl_interfaces/srv/DescribeParameters'], hidden: false, infra: true, servers: ['/ge/talker'], clients: [] },
            { name: '/ge/ge_container/_container/load_node', types: ['composition_interfaces/srv/LoadNode'], hidden: true, infra: false, servers: ['/ge/ge_container'], clients: [] },
        ],
        actions: [
            { name: '/ge/fibonacci', types: ['action_tutorials_interfaces/action/Fibonacci'], hidden: false, servers: ['/ge/fib_server'], clients: [] },
        ],
    };
}

export const DEFAULT_OPTS = { hidden: false, infra: false, services: false, actions: true, unused: false };
