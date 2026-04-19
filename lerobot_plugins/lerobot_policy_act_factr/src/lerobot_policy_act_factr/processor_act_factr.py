from lerobot.policies.act.processor_act import make_act_pre_post_processors


def make_act_factr_pre_post_processors(config, dataset_stats=None):
    """
    Reuse ACT's standard pre/post processors.
    """
    return make_act_pre_post_processors(config, dataset_stats)
