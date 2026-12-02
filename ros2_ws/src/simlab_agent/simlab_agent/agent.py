"""
Choosing the language model, and asking it once from the command line.

    ros2 run simlab_agent ask "where do I keep the milk?"     # the model only, no robot

`add_llm_arguments` and `make_client` are shared by every entry point that talks to the model
(ask, serve, evaluate), so they all take the same flags.
"""
import argparse
import json
import os
import sys

from ament_index_python.packages import get_package_share_directory
from simlab_agent.llm import OllamaClient, OpenAICompatibleClient
from simlab_agent.places import load_places


def default_places_file() -> str:
    return os.path.join(get_package_share_directory('simlab_bringup'), 'config', 'places.yaml')


def add_llm_arguments(parser: argparse.ArgumentParser):
    """Add the flags that pick the places file and the language model."""
    parser.add_argument('--places', default='',
                        help='places.yaml (default: simlab_bringup/config)')
    parser.add_argument('--backend', choices=['ollama', 'openai'], default='ollama')
    parser.add_argument('--model', default='qwen3.5:4b')
    parser.add_argument('--url', default='',
                        help='Ollama URL (default: the Windows host on port 11434)')
    parser.add_argument('--base-url', default='', help='OpenAI-compatible base URL, e.g. .../v1')
    parser.add_argument('--api-key-env', default='LLM_API_KEY',
                        help='environment variable holding the API key')


def make_client(args):
    if args.backend == 'openai':
        key = os.environ.get(args.api_key_env, '')
        if not key:
            sys.exit(f'Set {args.api_key_env} for the OpenAI-compatible backend.')
        return OpenAICompatibleClient(args.model, args.base_url, key)
    return OllamaClient(args.model, args.url)


def ask(argv=None):
    parser = argparse.ArgumentParser(description='Ask the model which place a command means.')
    parser.add_argument('command', help='what to tell the robot, in plain words')
    add_llm_arguments(parser)
    args = parser.parse_args(argv if argv is not None else sys.argv[1:])
    places = load_places(args.places or default_places_file())
    choice = make_client(args).choose(args.command, places)
    print(json.dumps({'command': args.command, 'place': choice.place, 'reason': choice.reason,
                      'model': choice.model, 'llm_s': round(choice.latency_s, 2)}))


if __name__ == '__main__':
    ask()
