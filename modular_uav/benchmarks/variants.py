"""Named combinations of declarative simulation fields used by the studies."""
BENCHMARK = {
    'centralised-regular': ('centralised', 'regular'),
    'distributed': ('distributed', 'regular'),
    'decentralised': ('decentralised', 'regular'),
    'distributed-optimised': ('distributed', 'optimised'),
    'decentralised-optimised': ('decentralised', 'optimised'),
}
SCALABILITY = {
    'centralised-regular': ('centralised', 'regular', 'serial'),
    'centralised-optimised': ('centralised', 'optimised', 'serial'),
    'centralised-threads': ('centralised', 'optimised_threads', 'serial'),
    'distributed-regular-mpi': ('distributed', 'regular', 'mpi'),
    'decentralised-regular-mpi': ('decentralised', 'regular', 'mpi'),
    'distributed-optimised-mpi': ('distributed', 'optimised', 'mpi'),
    'decentralised-optimised-mpi': ('decentralised', 'optimised', 'mpi'),
    'distributed-optimised-serial': ('distributed', 'optimised', 'serial'),
    'decentralised-optimised-serial': ('decentralised', 'optimised', 'serial'),
}
