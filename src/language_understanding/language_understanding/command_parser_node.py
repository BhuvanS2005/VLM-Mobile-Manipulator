"""/language/parse_command: natural language -> schema-validated, grounded task JSON."""
import json

import jsonschema
import rclpy
from mm_interfaces.srv import ParseCommand
from rclpy.node import Node

from language_understanding.ollama_client import OllamaClient, OllamaError
from language_understanding.schema import navigation_intent, postprocess, validate


class CommandParser(Node):
    def __init__(self):
        super().__init__('command_parser')
        self.client = OllamaClient(
            url=self.declare_parameter('ollama_url', 'http://localhost:11434').value,
            model=self.declare_parameter('model', 'qwen2.5vl:3b').value,
            timeout_s=self.declare_parameter('timeout_s', 90.0).value,
            keep_alive=self.declare_parameter('keep_alive', '30m').value,
            num_ctx=self.declare_parameter('num_ctx', 2048).value)
        self.max_len = self.declare_parameter('max_command_length', 300).value
        self.create_service(ParseCommand, '/language/parse_command', self.on_parse)
        ok = self.client.available()
        self.get_logger().info(f'command_parser ready (model {self.client.model} '
                               f'{"available" if ok else "NOT available"})')

    def on_parse(self, req, res):
        text = (req.text or '').strip()
        res.ok, res.task_json, res.clarification, res.error = False, '', '', ''
        if not text:
            res.status, res.clarification = 'invalid', 'Please type a command.'
            return res
        if len(text) > self.max_len:
            res.status, res.clarification = 'invalid', 'The command is too long. Please shorten it.'
            return res
        nav = navigation_intent(text)
        if nav is not None:                     # fixed phrases, no language model
            validate(nav)
            res.status, res.ok, res.task_json = 'ok', True, json.dumps(nav)
            self.get_logger().info(f'{text!r} -> go_to home (fixed phrase)')
            return res
        try:
            raw, content = self.client.parse(text)
            task, issues = postprocess(raw, text)
        except OllamaError as e:
            res.status, res.error = 'error', str(e)
            res.clarification = 'The language model is not available. Please try again.'
            self.get_logger().error(str(e))
            return res
        except jsonschema.ValidationError as e:
            res.status, res.error = 'invalid', f'schema: {e.message}'
            res.clarification = 'I could not understand the command. Please rephrase it.'
            self.get_logger().warn(f'schema-invalid model output for {text!r}: {e.message}')
            return res
        res.status = task['status']
        res.ok = task['status'] == 'ok'
        res.task_json = json.dumps(task)
        res.clarification = task['clarification'] or ''
        if issues:
            res.error = '; '.join(issues)
        self.get_logger().info(f'{text!r} -> {res.status} {res.task_json} {res.error}')
        return res


def main():
    rclpy.init()
    node = CommandParser()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
