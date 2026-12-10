"""Export the released 16-layer ADVersa-Plan Null policy for Apollo."""

import argparse
import os
from pathlib import Path
import sys

import torch


class SceneEncoder(torch.nn.Module):
    def __init__(self, model):
        super().__init__()
        self.model = model

    def forward(self, camera, status):
        return self.model.encode_context(camera, status)


class DenoiseStep(torch.nn.Module):
    def __init__(self, model):
        super().__init__()
        self.model = model
        self.register_buffer('cpu_noise', torch.randn(1, 8, 3, generator=torch.Generator().manual_seed(0)))
        # risk_dit_model._sample_trajectories draws on the input device. Keep
        # the RTX 3090 CUDA draw available to a CPU-only ONNX exporter too.
        cuda_noise = torch.tensor([
            -0.924662411, -0.425344229, -2.6438458, 0.145183861, -0.120866403, -0.579725742,
            -0.622851014, -0.328386903, -1.07454193, -0.363143951, -1.67105043, 2.26550484,
            0.311684787, -0.184189096, 1.28664267, 1.18195271, -0.12705934, 1.21689093,
            1.43532002, 1.06046057, -0.494131833, -1.42438102, -0.724434435, -1.29727352,
        ]).reshape(1, 8, 3)
        if torch.cuda.is_available():
            cuda_noise = torch.randn(1, 8, 3, device='cuda',
                                     generator=torch.Generator(device='cuda').manual_seed(0)).cpu()
        self.register_buffer('cuda_noise', cuda_noise)
        self.register_buffer('schedule', model._ddim_schedule(torch.device('cpu')))

    def forward(self, actions, context, condition, index, use_cuda_seed):
        i = index.long()
        initial = torch.where(use_cuda_seed > 0, self.cuda_noise, self.cpu_noise)
        actions = torch.where(index == 0, initial, actions)
        t = self.schedule[i]
        next_t = self.schedule[(i + 1).clamp(max=4)]
        eps = self.model.denoise(actions, t, context, condition)
        updated, _ = self.model._ddim_transition(actions, eps, t, next_t, 0., 0.)
        final, _ = self.model._ddim_transition(actions, eps, t, None, 0., 0.)
        return torch.where(index == 4, self.model.denorm_trajectory(final), updated)


class StaticRoPEAttention(torch.nn.Module):
    """V-JEPA attention with the rotary tables for the fixed 1 x 16 x 32 grid."""
    def __init__(self, original):
        super().__init__()
        self.qkv = original.qkv
        self.proj = original.proj
        self.heads = original.num_heads
        positions = original.separate_positions(torch.arange(512), 16, 32)
        cosines, sines = [], []
        for pos, dim in zip(positions, (original.d_dim, original.h_dim, original.w_dim)):
            omega = 1. / 10000 ** (torch.arange(dim // 2).float() / (dim / 2))
            phase = pos.float().unsqueeze(-1) * omega
            cosines.append(phase.cos().repeat(1, 2))
            # (-odd, even) is the released rotation with adjacent pairs swapped.
            sines.append(phase.sin().repeat(1, 2) * torch.tensor([-1., 1.]).repeat(dim // 2))
        tail = original.head_dim - sum(x.shape[1] for x in cosines)
        self.register_buffer('cosine', torch.cat([*cosines, torch.ones(512, tail)], dim=1))
        self.register_buffer('sine', torch.cat([*sines, torch.zeros(512, tail)], dim=1))
        self.register_buffer('swap', torch.arange(original.head_dim) ^ 1)

    def forward(self, x, mask=None, attn_mask=None, **kwargs):
        if mask is not None or attn_mask is not None:
            raise ValueError('Null export expects unmasked front-camera tokens')
        q, k, v = self.qkv(x).reshape(1, 512, 3, self.heads, -1).permute(2, 0, 3, 1, 4).unbind(0)
        q = q * self.cosine + q.index_select(-1, self.swap) * self.sine
        k = k * self.cosine + k.index_select(-1, self.swap) * self.sine
        attended = torch.nn.functional.scaled_dot_product_attention(q, k, v)
        return self.proj(attended.transpose(1, 2).reshape_as(x))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path, help='ADVersa_Plan-main checkout')
    parser.add_argument('checkpoint', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--step-only', action='store_true',
                        help='reuse the existing camera encoder when updating the DDIM graph')
    args = parser.parse_args()
    root = args.source.resolve()
    sys.path[:0] = [str(root / subdir) for subdir in
                    ('src', 'third_party/navsim_v2', 'third_party/vjepa_v2', 'third_party/nuplan')]
    os.environ['VJEPA_ROOT'] = str(root / 'third_party/vjepa_v2')
    os.environ['VJEPA_SKIP_PRETRAIN_LOAD'] = '1'
    from arbwam.stage2.planner.risk_dit_model import RiskDriveJEPADiTModel
    from nuplan.planning.simulation.trajectory.trajectory_sampling import TrajectorySampling

    torch.set_num_threads(4)
    torch.backends.mha.set_fastpath_enabled(False)
    model = RiskDriveJEPADiTModel(TrajectorySampling(time_horizon=4, interval_length=0.5),
                                  None, double_image=True, front_only=True, dit_layers=16)
    checkpoint = torch.load(args.checkpoint, weights_only=True, mmap=True, map_location='cpu')
    model.load_state_dict({k.removeprefix('agent._model.'): v
                           for k, v in checkpoint['state_dict'].items()}, strict=True)
    encoder = SceneEncoder(model).eval()
    step = DenoiseStep(model).eval()
    generator = torch.Generator().manual_seed(1)
    inputs = (torch.rand(1, 3, 2, 256, 512, generator=generator),
              torch.rand(1, 8, generator=generator))
    args.output.mkdir(parents=True, exist_ok=True)
    options = dict(opset_version=17, dynamo=False)
    with torch.no_grad():
        reference = model(*inputs)['trajectory']
        original_context = encoder(*inputs)
        context, condition = original_context
        if not args.step_only:
            for block in model.image_encoder.blocks:
                block.attn = StaticRoPEAttention(block.attn)
            context, condition = encoder(*inputs)
            torch.testing.assert_close((context, condition), original_context, rtol=1e-5, atol=1e-5)
        actions = torch.zeros(1, 8, 3)
        for index in range(5):
            actions = step(actions, context, condition, torch.tensor([float(index)]), torch.zeros(1))
        torch.testing.assert_close(actions, reference, rtol=1e-5, atol=1e-5)
        torch.onnx.export(step, (actions, context, condition, torch.zeros(1), torch.ones(1)),
                          str(args.output / 'step_seeded.onnx'),
                          input_names=['actions', 'context', 'condition', 'index', 'use_cuda_seed'],
                          output_names=['result'], **options)
        if not args.step_only:
            torch.onnx.export(encoder, inputs, str(args.output / 'context.onnx'),
                              input_names=['camera', 'status'],
                              output_names=['context', 'condition'], **options)


if __name__ == '__main__':
    main()
