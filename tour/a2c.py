#!/usr/bin/env python3
# our a2c agent. we train it with "python3 a2c.py train --map" (on the floor plan, way faster
# than gazebo) and ctrl+c saves the policy. then "python3 a2c.py tour" drives the real tour.
# --resume keeps training from the saved policy, --legs 0 1 trains only some legs

import argparse
import os
import random

import numpy as np
import rclpy
import torch
import torch.nn as nn
from rclpy.signals import SignalHandlerOptions

from house_env import FRONT_DOOR, LEGS, OBS_SIZE, STEP_TIME, TOUR_STOPS, TURN_RATES, HouseEnv, MapEnv

torch.set_num_threads(1) # small network, more threads just fight with gazebo


# hyperparameters
HIDDEN_SIZE = 128
LEARNING_RATE = 3e-4
GAMMA = 0.99 # discount
ROLLOUT_STEPS = 16 # steps between updates
VALUE_WEIGHT = 0.5 # critic loss weight
ENTROPY_WEIGHT = 0.01 # keeps it exploring

SAVE_DIR = '/workspace/tour/checkpoints'
POLICY_PATH = f'{SAVE_DIR}/policy.pt'
LOG_PATH = f'{SAVE_DIR}/log.csv'


class ActorCritic(nn.Module):
    # shared body, actor head (turn rate) + critic head (state value)
    def __init__(self):
        super().__init__()
        self.body = nn.Sequential(nn.Linear(OBS_SIZE, HIDDEN_SIZE), nn.Tanh(),
                                  nn.Linear(HIDDEN_SIZE, HIDDEN_SIZE), nn.Tanh())
        self.actor = nn.Linear(HIDDEN_SIZE, len(TURN_RATES))
        self.critic = nn.Linear(HIDDEN_SIZE, 1)

    def forward(self, obs):
        features = self.body(torch.as_tensor(obs))
        return self.actor(features), self.critic(features).squeeze(-1)


def pick_action(model, obs, greedy=False):
    with torch.no_grad():
        logits, _ = model(obs)
    if greedy: # best action, for the real tour
        return int(logits.argmax())
    return int(torch.distributions.Categorical(logits=logits).sample())


def update(model, optimizer, observations, actions, rewards, dones, next_obs):
    # n-step returns, backwards from the end. the critic guesses past the rollout
    with torch.no_grad():
        _, next_value = model(next_obs)
    future = float(next_value)
    returns = []
    for reward, done in zip(reversed(rewards), reversed(dones)):
        if done:
            future = 0.0 # episode ended, nothing after
        future = reward + GAMMA * future
        returns.insert(0, future)

    logits, values = model(np.array(observations))
    dist = torch.distributions.Categorical(logits=logits)
    # advantage = better or worse than the critic expected
    advantages = torch.tensor(returns, dtype=torch.float32) - values

    actor_loss = -(dist.log_prob(torch.tensor(actions)) * advantages.detach()).mean()
    critic_loss = advantages.pow(2).mean()
    loss = actor_loss + VALUE_WEIGHT * critic_loss - ENTROPY_WEIGHT * dist.entropy().mean()

    optimizer.zero_grad()
    loss.backward()
    nn.utils.clip_grad_norm_(model.parameters(), 0.5) # no huge updates
    optimizer.step()


def train(env, model, legs):
    optimizer = torch.optim.Adam(model.parameters(), lr=LEARNING_RATE)
    new_log = not os.path.exists(LOG_PATH)
    log = open(LOG_PATH, 'a')
    if new_log:
        log.write('episode,leg,outcome,steps,reward\n')

    episode = 0
    total_reward = 0.0
    recent = [] # goal reached or not, last 50 episodes
    leg = random.choice(legs)
    obs = env.reset(LEGS[leg], anywhere=True)
    try:
        while True:
            observations, actions, rewards, dones = [], [], [], []
            for _ in range(ROLLOUT_STEPS):
                action = pick_action(model, obs)
                next_obs, reward, done, outcome = env.step(action)
                observations.append(obs)
                actions.append(action)
                rewards.append(reward)
                dones.append(done)
                total_reward += reward
                obs = next_obs

                if done:
                    episode += 1
                    log.write(f'{episode},{leg},{outcome},{env.steps},{total_reward:.1f}\n')
                    recent = (recent + [outcome == 'goal'])[-50:]
                    if episode % 100 == 0:
                        print(f'episode {episode}: reached the goal in {sum(recent)}/{len(recent)} of the last episodes')
                        log.flush()
                        torch.save(model.state_dict(), POLICY_PATH)
                    leg = random.choice(legs)
                    obs = env.reset(LEGS[leg], anywhere=random.random() < 0.5)
                    total_reward = 0.0

            update(model, optimizer, observations, actions, rewards, dones, obs)
    except KeyboardInterrupt:
        torch.save(model.state_dict(), POLICY_PATH)
        print(f'saved {POLICY_PATH} after {episode} episodes')
        log.close()


def drive_leg(env, model, obs):
    # greedy policy until the leg ends, returns the outcome and the avg steering change per step
    turns = [env.last_turn]
    done = False
    while not done:
        action = pick_action(model, obs, greedy=True)
        obs, _, done, outcome = env.step(action)
        turns.append(TURN_RATES[action])
    return outcome, np.mean(np.abs(np.diff(turns)))


def tour(env, model):
    env.teleport(FRONT_DOOR[0], FRONT_DOOR[1], 0.0)
    env.wait(0.5)
    reached = 0
    for name, x, y in TOUR_STOPS:
        outcome, steering = drive_leg(env, model, env.set_goal(x, y))
        print(f'{name}: {outcome} after {env.steps * STEP_TIME:.0f} s, steering change {steering:.3f} rad/s per step')
        if outcome == 'goal':
            env.spin_360()
            reached += 1
    print(f'reached {reached}/{len(TOUR_STOPS)} stops')


def evaluate(env, model, episodes=20):
    # success and smoothness per leg
    for leg in range(len(LEGS)):
        results = [drive_leg(env, model, env.reset(LEGS[leg])) for _ in range(episodes)]
        goals = sum(outcome == 'goal' for outcome, _ in results)
        steering = np.mean([change for _, change in results])
        print(f'leg {leg}: goal {goals}/{episodes}, steering change {steering:.3f} rad/s per step')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=['train', 'tour', 'eval'])
    parser.add_argument('--legs', type=int, nargs='+', default=list(range(len(LEGS))))
    parser.add_argument('--resume', action='store_true')
    parser.add_argument('--map', action='store_true')
    args = parser.parse_args()

    # handle ctrl+c ourselves so the policy gets saved
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    env = MapEnv() if args.map else HouseEnv()
    model = ActorCritic()
    os.makedirs(SAVE_DIR, exist_ok=True)
    if args.resume or args.mode != 'train':
        model.load_state_dict(torch.load(POLICY_PATH, weights_only=True))

    try:
        if args.mode == 'train':
            train(env, model, args.legs)
        elif args.mode == 'eval':
            evaluate(env, model)
        else:
            tour(env, model)
    except KeyboardInterrupt:
        pass
    finally:
        if not args.map:
            env.drive(0, 0)
        rclpy.shutdown()


if __name__ == '__main__':
    main()
