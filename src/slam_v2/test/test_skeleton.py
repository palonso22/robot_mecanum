"""Placeholder until the first algorithm module exists: the package and its node import."""


def test_node_imports():
    from slam_v2 import slam_node
    assert callable(slam_node.main)
