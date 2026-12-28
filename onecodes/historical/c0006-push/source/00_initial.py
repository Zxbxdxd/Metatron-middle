result = robo.call('observe', mode='capture')
ctx['initial_rgb'] = result['observation']['vision']